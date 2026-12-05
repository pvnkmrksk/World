"""3D Sky, Terrain, and Object scene-graph builders for MultiMoVR."""

from __future__ import annotations

from typing import Any

from panda3d.core import (
    AmbientLight,
    CompassEffect,
    DirectionalLight,
    Filename,
    NodePath,
    Vec3,
    Vec4,
)

from classes.assets import AssetResolver, safe_cache_bam_path


class Sky:
    """Loads and attaches the 3D skysphere or sky-dome."""

    def __init__(self, showbase: Any):
        self.sb = showbase
        self.resolver = AssetResolver(showbase)
        self.skysphere: NodePath | None = None

    def createSky(
        self,
        loadNullModels: bool | None = None,
        loadNullSky: bool | None = None,
        loadNullGrass: bool | None = None,
        skyMapNull: str | None = None,
        skyMap: str | None = None,
        maxDistance: float | None = None,
        humanDisplay: bool | None = None,
    ) -> NodePath:
        params = getattr(self.sb, "parameters", {})
        use_null = bool(params.get("loadNullSky", False) if loadNullSky is None else loadNullSky)
        if loadNullModels:
            use_null = True
        null_path = str(params.get("skyMapNull", "models/sky_null.egg") if skyMapNull is None else skyMapNull)
        sky_path = str(params.get("skyMap", "models/sky.egg") if skyMap is None else skyMap)
        max_dist = float(params.get("maxDistance", 9999.0) if maxDistance is None else maxDistance)

        if use_null:
            self.skysphere = self.resolver.load_sky(null_path, is_null=True)
            self.skysphere.setScale(min(9000.0, max(65.0, max_dist)))
            self.skysphere.setZ(-3.0)
        else:
            # Honour explicit cubemap .bam skyboxes (ame_siege.bam, ame_desert.bam, ely_hills)
            is_cubemap_bam = sky_path.lower().endswith(".bam") or "hills" in sky_path.lower()
            self.skysphere = self.resolver.load_sky(sky_path, is_null=False)
            if is_cubemap_bam:
                self.skysphere.setBin("background", 1)
                self.skysphere.setDepthWrite(False)
                self.skysphere.setLightOff()
                self.skysphere.setScale(min(9000.0, max(500.0, max_dist)))
            else:
                self.skysphere.setScale(min(9000.0, max(65.0, max_dist)))
                self.skysphere.setZ(-3.0)

        self.skysphere.setEffect(CompassEffect.make(self.sb.render))
        self.skysphere.reparentTo(self.sb.render)
        return self.skysphere


class Terrain:
    """Configures symmetrical arena lighting and builds the shifted terrain NodePath."""

    def __init__(self, showbase: Any):
        self.sb = showbase
        self.resolver = AssetResolver(showbase)
        self.terrain: NodePath | None = None

        self.ambientLight = AmbientLight("ambientLight")
        self.ambientLight.setColor(Vec4(0.36, 0.36, 0.36, 1.0))
        self.ambientNode = self.sb.render.attachNewNode(self.ambientLight)

        directionalLight2 = DirectionalLight("directionalLight2")
        directionalLight2.setDirection(Vec3(-1.0, 1.0, -1.0))
        directionalLight2.setColor(Vec4(0.85, 0.85, 0.82, 1.0))
        directionalLight2.setSpecularColor(Vec4(0.6, 0.6, 0.6, 1.0))

        directionalLight3 = DirectionalLight("directionalLight3")
        directionalLight3.setDirection(Vec3(1.0, 1.0, -1.0))
        directionalLight3.setColor(Vec4(0.85, 0.85, 0.82, 1.0))
        directionalLight3.setSpecularColor(Vec4(0.6, 0.6, 0.6, 1.0))

        self.sb.render.setLight(self.ambientNode)
        self.sb.render.setLight(self.sb.render.attachNewNode(directionalLight2))
        self.sb.render.setLight(self.sb.render.attachNewNode(directionalLight3))

    def initTerrain(
        self,
        modelHeightMap: str | None = None,
        modelTextureMapNull: str | None = None,
        modelTextureMap: str | None = None,
        loadNullModels: bool | None = None,
        loadNullGrass: bool | None = None,
        worldSize: float | None = None,
    ) -> NodePath:
        params = getattr(self.sb, "parameters", {})
        use_null = bool(params.get("loadNullGrass", False) if loadNullGrass is None else loadNullGrass)
        if loadNullModels:
            use_null = True
        tex_map = str(
            params.get("modelTextureMap", "models/grass_a.egg")
            if modelTextureMap is None
            else modelTextureMap
        )
        null_map = str(
            params.get("modelTextureMapNull", "models/3D_Models/terrain/terrain_null.egg")
            if modelTextureMapNull is None
            else modelTextureMapNull
        )
        w_size = float(params.get("worldSize", 1025) if worldSize is None else worldSize)
        shift = ((w_size - 1.0) / 2.0) + 1.0

        mesh = self.resolver.load_terrain(
            null_map if use_null else tex_map, world_size=w_size, is_null=use_null
        )
        mesh.setPos(shift, shift, 0.0)

        # Wrap under a (0,0,0) root node so player/object coordinates remain relative to (0,0,0)
        # without overwriting tracked .bam files on disk.
        self.terrain = NodePath("world_terrain_origin")
        self.terrain.setPos(0.0, 0.0, 0.0)
        mesh.reparentTo(self.terrain)
        self.terrain.reparentTo(self.sb.render)
        self.terrain.setShaderAuto()
        return self.terrain

    def generate(
        self,
        modelSizeSuffix: str | None = None,
        loadingString: str | None = None,
    ) -> NodePath:
        params = getattr(self.sb, "parameters", {})
        size_sfx = str(params.get("modelSizeSuffix", "1025") if modelSizeSuffix is None else modelSizeSuffix)
        ls = str(params.get("loadingString", "11") if loadingString is None else loadingString)
        cache_path = safe_cache_bam_path(size_sfx, ls)
        self.worldFilename = str(cache_path)
        self.sb.render.writeBamFile(Filename.fromOsSpecific(self.worldFilename))
        self.worldModel = self.sb.loader.loadModel(Filename.fromOsSpecific(self.worldFilename))
        self.worldModel.reparentTo(self.sb.render)
        return self.worldModel


class Object:
    """Loads, scales, and positions 3D target objects in the VR arena."""

    def __init__(self, showbase: Any):
        self.sb = showbase
        self.resolver = AssetResolver(showbase)

    def getObjects(self, objPath: str, objScale: float) -> NodePath:
        return self.resolver.load_object(objPath, objScale)

    def moveObjects(self, position: tuple[float, ...] | list[float] | None, obj: NodePath | None) -> None:
        if obj is None or position is None:
            return
        try:
            px = float(position[0])
            py = float(position[1])
            pz = float(position[2]) if len(position) > 2 else 0.0
            obj.setPos(px, py, pz)
            obj.reparentTo(self.sb.render)
            obj.setShaderAuto()
        except (AttributeError, TypeError, IndexError):
            pass
