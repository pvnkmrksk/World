(function () {
  const header = document.getElementById('siteHeader');
  const hero = document.querySelector('.hero');

  function syncHeader() {
    if (!header || !hero) return;
    const threshold = Math.max(80, hero.offsetHeight - 72);
    header.classList.toggle('is-scrolled', window.scrollY >= threshold);
  }

  window.addEventListener('scroll', syncHeader, { passive: true });
  window.addEventListener('resize', syncHeader, { passive: true });
  syncHeader();

  // Ensure hero and all five supplementary films autoplay seamlessly
  const videos = Array.from(document.querySelectorAll('video'));
  function ensurePlaying(video) {
    video.muted = true;
    video.defaultMuted = true;
    video.playsInline = true;
    if (video.paused) {
      const p = video.play();
      if (p && typeof p.catch === 'function') {
        p.catch(function () {});
      }
    }
  }

  videos.forEach(function (video) {
    ensurePlaying(video);
    video.addEventListener('loadeddata', function () {
      ensurePlaying(video);
    });
    video.addEventListener('canplay', function () {
      ensurePlaying(video);
    });
  });

  document.addEventListener('visibilitychange', function () {
    if (!document.hidden) {
      videos.forEach(ensurePlaying);
    }
  });

  // Copy buttons for quickstart and BibTeX
  document.querySelectorAll('[data-copy-target]').forEach(function (btn) {
    btn.addEventListener('click', function () {
      const target = document.getElementById(btn.getAttribute('data-copy-target'));
      if (!target || !navigator.clipboard) return;
      const original = btn.textContent;
      navigator.clipboard.writeText(target.textContent.trim()).then(function () {
        btn.textContent = 'Copied';
        setTimeout(function () {
          btn.textContent = original;
        }, 1600);
      });
    });
  });

  // Minimal viewer modal for figures, screenshots, and scrubbable films
  const lightbox = document.getElementById('lightbox');
  const stage = document.getElementById('lightboxStage');
  const captionEl = document.getElementById('lightboxCaption');
  const closeBtn = document.getElementById('lightboxClose');

  function openImageModal(src, caption) {
    if (!lightbox || !stage) return;
    stage.innerHTML = '';
    const img = document.createElement('img');
    img.src = src;
    img.alt = caption || '';
    stage.appendChild(img);
    if (captionEl) captionEl.textContent = caption || '';
    lightbox.hidden = false;
  }

  function openVideoModal(src, caption) {
    if (!lightbox || !stage) return;
    stage.innerHTML = '';
    const vid = document.createElement('video');
    vid.src = src;
    vid.controls = true;
    vid.autoplay = true;
    vid.loop = true;
    vid.muted = true;
    vid.playsInline = true;
    stage.appendChild(vid);
    if (captionEl) captionEl.textContent = caption || '';
    lightbox.hidden = false;
    vid.play().catch(function () {});
  }

  function closeModal() {
    if (!lightbox || !stage) return;
    lightbox.hidden = true;
    stage.innerHTML = '';
  }

  document.querySelectorAll('[data-lightbox]').forEach(function (el) {
    el.addEventListener('click', function () {
      openImageModal(el.getAttribute('data-lightbox'), el.getAttribute('data-caption'));
    });
  });

  document.querySelectorAll('[data-video-modal]').forEach(function (el) {
    el.addEventListener('click', function () {
      openVideoModal(el.getAttribute('data-video-modal'), el.getAttribute('data-caption'));
    });
  });

  if (closeBtn) {
    closeBtn.addEventListener('click', closeModal);
  }

  if (lightbox) {
    lightbox.addEventListener('click', function (e) {
      if (e.target === lightbox || e.target === stage) {
        closeModal();
      }
    });
  }

  document.addEventListener('keydown', function (e) {
    if (e.key === 'Escape' && lightbox && !lightbox.hidden) {
      closeModal();
    }
  });
})();
