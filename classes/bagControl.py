"""Session recording controller (portable CSV/JSON default + optional legacy rosbag support)."""

from __future__ import annotations

import os
import subprocess
import time
import zipfile
from datetime import datetime
from pathlib import Path
from typing import Any

from classes.backends.recorder import SessionRecorder
from helping.config import REPO_ROOT


class BagControl:
    """Manages session recording in standalone mode (CSV + JSON) or legacy ROS 1 bag mode."""

    def __init__(
        self,
        showBase: Any,
        bagType: str,
        topics: str = "",
        parameters: dict[str, Any] | None = None,
        use_rosbag: bool = False,
    ):
        self.sb = showBase
        self.bagType = bagType
        self.topics = topics
        self.parameters = dict(parameters or {})
        self.use_rosbag = bool(use_rosbag)
        self.runBagCommand: subprocess.Popen | None = None
        self.recorder = SessionRecorder(self.parameters, run_tag=bagType)
        self.bagFilename: str = ""
        self.zipFilename: str = ""
        self.startBag()

    def startBag(self) -> None:
        run_dir = self.recorder.start()
        self.bagFilename = str(run_dir / self.bagType)
        self.zipFilename = f"{self.bagFilename}.zip"

        if self.use_rosbag:
            self._start_rosbag()

    def _start_rosbag(self) -> None:
        try:
            cmd = ["rosbag", "record", "--lz4", f"--output-name={self.bagFilename}"] + self.topics.split()
            self.runBagCommand = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        except FileNotFoundError:
            self.runBagCommand = None

    def record_frame(
        self,
        telemetry_packet: dict[str, Any],
        *,
        o1_pos: tuple[float, float, float] | None = None,
        o2_pos: tuple[float, float, float] | None = None,
        impose: float = 0.0,
        pf_stim_state: float = 0.0,
    ) -> None:
        self.recorder.record_frame(
            telemetry_packet,
            o1_pos=o1_pos,
            o2_pos=o2_pos,
            impose=impose,
            pf_stim_state=pf_stim_state,
        )

    def stopbag(self) -> None:
        self.recorder.stop()
        if self.use_rosbag and self.runBagCommand is not None:
            self.terminate_ros_node("/record")
            self.addMetadata()

    def addMetadata(self) -> None:
        self.zipRepo()
        models = [
            self.parameters.get("object1", ""),
            self.parameters.get("object2", ""),
            self.parameters.get("modelTextureMap", ""),
            self.parameters.get("skyMap", ""),
            self.parameters.get("modelTextureMapNull", ""),
            self.parameters.get("skyMapNull", ""),
            self.parameters.get("redTexPath", ""),
            self.parameters.get("treeTexPath", ""),
            self.parameters.get("greenTexPath", ""),
            self.parameters.get("modelHeightMap", ""),
        ]
        self.appendModels([m for m in models if m])

        if not self.use_rosbag:
            return
        try:
            import json
            import rosbag  # type: ignore
            from std_msgs.msg import String  # type: ignore

            bag_name = self.bagFilename + ".bag"
            if not os.path.exists(bag_name):
                return
            if self.bagType == "full":
                time.sleep(1.0)
            metadata_msg = String(json.dumps({"parameters": self.parameters}))
            with rosbag.Bag(bag_name, "a") as bag:
                tstamp = None
                for _, _, t in bag.read_messages():
                    tstamp = t
                    break
                if tstamp is not None:
                    bag.write("/metadata", metadata_msg, tstamp)
        except Exception:
            pass

    def zipRepo(self) -> None:
        try:
            stash_proc = subprocess.run(
                ["git", "stash", "create"],
                cwd=str(REPO_ROOT),
                capture_output=True,
                text=True,
                check=False,
            )
            git_hash = stash_proc.stdout.strip()
            if not git_hash:
                rev_proc = subprocess.run(
                    ["git", "rev-parse", "HEAD"],
                    cwd=str(REPO_ROOT),
                    capture_output=True,
                    text=True,
                    check=False,
                )
                git_hash = rev_proc.stdout.strip()
            if git_hash:
                subprocess.run(
                    ["git", "archive", "-o", self.zipFilename, git_hash],
                    cwd=str(REPO_ROOT),
                    check=False,
                )
        except Exception:
            pass

    def appendModels(self, models: list[str]) -> None:
        if not self.zipFilename:
            return
        tex_seen: set[Path] = set()
        with zipfile.ZipFile(self.zipFilename, "a", zipfile.ZIP_DEFLATED) as zf:
            for fname in models:
                p = (REPO_ROOT / fname).resolve() if not os.path.isabs(fname) else Path(fname).resolve()
                if not p.is_file():
                    continue
                try:
                    rel = p.relative_to(REPO_ROOT).as_posix()
                except ValueError:
                    rel = p.name
                zf.write(p, arcname=rel)

                tex_dir = p.parent / "tex"
                if tex_dir.is_dir() and tex_dir not in tex_seen:
                    tex_seen.add(tex_dir)
                    for child in sorted(tex_dir.iterdir()):
                        if child.is_file():
                            try:
                                child_rel = child.relative_to(REPO_ROOT).as_posix()
                            except ValueError:
                                child_rel = f"tex/{child.name}"
                            zf.write(child, arcname=child_rel)

    def terminate_ros_node(self, prefix: str) -> None:
        try:
            proc = subprocess.run(
                ["rosnode", "list"], capture_output=True, text=True, timeout=3.0, check=False
            )
            if proc.returncode == 0:
                for line in proc.stdout.splitlines():
                    node = line.strip()
                    if node.startswith(prefix):
                        subprocess.run(["rosnode", "kill", node], check=False)
        except Exception:
            pass
