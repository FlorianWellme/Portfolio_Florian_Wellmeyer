// js/main.js: UI behaviour (navigation, depth gauge, bubbles, tabs, filters, modals)

document.addEventListener("DOMContentLoaded", () => {
  const reduceMotion = window.matchMedia("(prefers-reduced-motion: reduce)").matches;

  /* ---------- Header + nav ---------- */
  const header = document.querySelector(".site-header");
  const navToggle = document.querySelector(".nav-toggle");
  const navLinks = document.querySelector(".nav-links");

  navToggle.addEventListener("click", () => {
    const open = navLinks.classList.toggle("open");
    navToggle.setAttribute("aria-expanded", open);
  });
  navLinks.querySelectorAll("a").forEach(a =>
    a.addEventListener("click", () => {
      navLinks.classList.remove("open");
      navToggle.setAttribute("aria-expanded", "false");
    })
  );

  /* ---------- Depth gauge + background darkening ---------- */
  const marker = document.querySelector(".depth-marker");
  const depthValue = document.querySelector(".depth-value");
  const MAX_DEPTH = 300; // metres, AQUILA-6 rated depth

  const onScroll = () => {
    const max = document.documentElement.scrollHeight - window.innerHeight;
    const ratio = max > 0 ? Math.min(window.scrollY / max, 1) : 0;
    document.documentElement.style.setProperty("--depth", ratio.toFixed(3));
    header.classList.toggle("scrolled", window.scrollY > 30);
    if (marker) marker.style.top = `${ratio * 100}%`;
    if (depthValue) depthValue.textContent = `${String(Math.round(ratio * MAX_DEPTH)).padStart(3, "0")} m`;
  };
  window.addEventListener("scroll", onScroll, { passive: true });
  onScroll();

  /* ---------- Active nav link ---------- */
  const sections = [...document.querySelectorAll("main section[id]")];
  const linkFor = id => navLinks.querySelector(`a[href="#${id}"]`);
  const spy = new IntersectionObserver(entries => {
    entries.forEach(e => {
      if (e.isIntersecting) {
        navLinks.querySelectorAll("a").forEach(a => a.classList.remove("active"));
        const l = linkFor(e.target.id);
        if (l && !l.classList.contains("nav-cta")) l.classList.add("active");
      }
    });
  }, { rootMargin: "-45% 0px -50% 0px" });
  sections.forEach(s => spy.observe(s));

  /* ---------- Reveal on scroll ---------- */
  const revealObs = new IntersectionObserver(entries => {
    entries.forEach(e => {
      if (e.isIntersecting) {
        e.target.classList.add("visible");
        e.target.querySelectorAll(".lang-bar i").forEach(i => (i.style.width = i.dataset.level + "%"));
        revealObs.unobserve(e.target);
      }
    });
  }, { threshold: 0.12 });
  document.querySelectorAll(".reveal").forEach(el => revealObs.observe(el));

  /* ---------- Typed role ---------- */
  const typed = document.getElementById("typed");
  const roles = ["Robotics Engineer", "Embedded C/C++ Developer", "Marine Robotics Enthusiast", "Qt HMI Developer", "ROS2 & Simulation"];
  if (typed && !reduceMotion) {
    let r = 0, c = roles[0].length, deleting = true;
    const tick = () => {
      const word = roles[r];
      if (deleting) {
        c--;
        if (c === 0) { deleting = false; r = (r + 1) % roles.length; }
      } else {
        c++;
        if (c === roles[r].length) { deleting = true; typed.textContent = roles[r]; return setTimeout(tick, 2200); }
      }
      typed.textContent = (deleting ? word : roles[r]).slice(0, c);
      setTimeout(tick, deleting ? 40 : 75);
    };
    setTimeout(tick, 2500);
  }

  /* ---------- Count-up stats ---------- */
  const counters = document.querySelectorAll("[data-count]");
  const countObs = new IntersectionObserver(entries => {
    entries.forEach(e => {
      if (!e.isIntersecting) return;
      const el = e.target, target = +el.dataset.count, suffix = el.dataset.suffix || "";
      const start = performance.now(), dur = 1200;
      const step = now => {
        const p = Math.min((now - start) / dur, 1);
        el.textContent = Math.round(target * (1 - Math.pow(1 - p, 3))) + (p === 1 ? suffix : "");
        if (p < 1) requestAnimationFrame(step);
      };
      requestAnimationFrame(step);
      countObs.unobserve(el);
    });
  });
  counters.forEach(c => countObs.observe(c));

  /* ---------- Bubbles ---------- */
  const canvas = document.getElementById("bubbles");
  if (canvas && !reduceMotion) {
    const ctx = canvas.getContext("2d");
    let w, h, bubbles = [];
    const resize = () => {
      w = canvas.width = window.innerWidth;
      h = canvas.height = window.innerHeight;
      const n = Math.round(Math.min(60, w / 25));
      bubbles = Array.from({ length: n }, () => newBubble(true));
    };
    const newBubble = (anywhere) => ({
      x: Math.random() * w,
      y: anywhere ? Math.random() * h : h + 10,
      r: Math.random() * 2.6 + 0.6,
      s: Math.random() * 0.5 + 0.15,
      o: Math.random() * 0.35 + 0.08,
      p: Math.random() * Math.PI * 2
    });
    const draw = () => {
      ctx.clearRect(0, 0, w, h);
      for (const b of bubbles) {
        b.y -= b.s;
        b.p += 0.02;
        b.x += Math.sin(b.p) * 0.25;
        if (b.y < -10) Object.assign(b, newBubble(false));
        ctx.beginPath();
        ctx.arc(b.x, b.y, b.r, 0, Math.PI * 2);
        ctx.strokeStyle = `rgba(150, 230, 245, ${b.o})`;
        ctx.lineWidth = 1;
        ctx.stroke();
      }
      requestAnimationFrame(draw);
    };
    window.addEventListener("resize", resize);
    resize();
    draw();
  }

  /* ---------- Aquila tabs ---------- */
  document.querySelectorAll(".aquila-tabs .tab-btn").forEach(btn => {
    btn.addEventListener("click", () => {
      const wrap = btn.closest(".aquila-tabs");
      wrap.querySelectorAll(".tab-btn").forEach(b => b.classList.remove("active"));
      wrap.querySelectorAll(".tab-panel").forEach(p => p.classList.remove("active"));
      btn.classList.add("active");
      document.getElementById(btn.dataset.tab).classList.add("active");
    });
  });

  /* ---------- Project filters ---------- */
  const cards = document.querySelectorAll(".project-card");
  document.querySelectorAll("[data-filter]").forEach(btn => {
    btn.addEventListener("click", () => {
      document.querySelectorAll("[data-filter]").forEach(b => b.classList.remove("active"));
      btn.classList.add("active");
      const f = btn.dataset.filter;
      cards.forEach(card => {
        const show = f === "all" || card.dataset.cat.split(" ").includes(f);
        card.classList.toggle("hidden", !show);
      });
    });
  });

  // Preview video plays on hover
  cards.forEach(card => {
    const v = card.querySelector(".project-thumb video");
    if (!v) return;
    card.addEventListener("mouseenter", () => v.play().catch(() => {}));
    card.addEventListener("mouseleave", () => v.pause());
  });

  /* ---------- Modal ---------- */
  const modal = document.createElement("div");
  modal.className = "modal";
  modal.innerHTML = `<div class="modal-content" role="dialog" aria-modal="true"><span class="close" aria-label="Close">&times;</span><div id="modal-body"></div></div>`;
  document.body.appendChild(modal);
  const modalBody = modal.querySelector("#modal-body");

  const openModal = html => {
    modalBody.innerHTML = `<div class="popup-text">${html}</div>`;
    modal.classList.add("show");
    modal.scrollTop = 0;
    document.body.style.overflow = "hidden";
  };
  const closeModal = () => {
    modal.classList.remove("show");
    document.body.style.overflow = "";
    modalBody.querySelectorAll("video").forEach(v => v.pause());
  };

  cards.forEach(card =>
    card.addEventListener("click", () => openModal(window.projectDetails[card.dataset.project] || ""))
  );
  document.querySelectorAll("[data-open-project]").forEach(btn =>
    btn.addEventListener("click", () => openModal(window.projectDetails[btn.dataset.openProject] || ""))
  );
  document.querySelectorAll("[data-open-formation]").forEach(btn =>
    btn.addEventListener("click", () => openModal(window.formationDetails[btn.dataset.openFormation] || ""))
  );

  modal.querySelector(".close").addEventListener("click", closeModal);
  modal.addEventListener("click", e => { if (e.target === modal) closeModal(); });

  /* ---------- Lightbox ---------- */
  const lightbox = document.getElementById("lightbox");
  const lbImg = lightbox.querySelector("img");
  const openLightbox = (src, alt = "") => {
    lbImg.src = src;
    lbImg.alt = alt;
    lightbox.classList.add("show");
  };
  const closeLightbox = () => lightbox.classList.remove("show");

  document.addEventListener("click", e => {
    const img = e.target.closest("img[data-lightbox], .popup-image");
    if (img) return openLightbox(img.src, img.alt);
    const fig = e.target.closest("[data-lightbox-src]");
    if (fig) openLightbox(fig.dataset.lightboxSrc, fig.querySelector("img")?.alt);
  });
  lightbox.addEventListener("click", closeLightbox);

  document.addEventListener("keydown", e => {
    if (e.key !== "Escape") return;
    if (lightbox.classList.contains("show")) return closeLightbox();
    closeModal();
    hiddenPopup.style.display = "none";
  });

  /* ---------- Hidden message ---------- */
  const hiddenMessage = document.getElementById("hiddenMessage");
  const hiddenPopup = document.getElementById("hiddenPopup");
  hiddenMessage.addEventListener("click", () => (hiddenPopup.style.display = "flex"));
  document.querySelector(".close-popup").addEventListener("click", () => (hiddenPopup.style.display = "none"));
  hiddenPopup.addEventListener("click", e => { if (e.target === hiddenPopup) hiddenPopup.style.display = "none"; });
});
