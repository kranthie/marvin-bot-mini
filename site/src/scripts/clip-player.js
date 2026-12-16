// Keep the three source labels and the robot's feet visible while paused.
// Without JavaScript the same videos use native controls.
function enhance(video) {
  const count = Number(video.dataset.frames);
  const player = video.parentElement;
  const bar = document.createElement('span');
  bar.className = 'clip-bar';
  bar.setAttribute('role', 'group');
  bar.setAttribute('aria-label', video.getAttribute('aria-label'));
  bar.innerHTML = `
    <button type="button" class="play">Play</button>
    <button type="button" title="Previous frame" aria-label="Previous frame">‹</button>
    <input type="range" min="1" max="${count}" value="1" aria-label="Video frame">
    <button type="button" title="Next frame" aria-label="Next frame">›</button>
    <span class="counter"></span>
    <button type="button" title="Expand video" aria-label="Expand video">⛶</button>`;
  const [play, prev, next, full] = bar.querySelectorAll('button');
  const range = bar.querySelector('input');
  const counter = bar.querySelector('.counter');
  let pending = null;
  function display(frame) {
    range.value = frame;
    counter.textContent = frame + ' / ' + count;
    range.setAttribute('aria-valuetext', 'Frame ' + frame + ' of ' + count);
  }
  function sync(time, frameTimestamp = false) {
    if (pending === null && video.duration) {
      const position = time / video.duration * count;
      display(Math.min(count, 1 + (frameTimestamp ? Math.round(position) : Math.floor(position))));
    }
  }
  function seek() {
    if (pending === null) return;
    // Seek into the middle of a frame to avoid timestamp rounding at boundaries.
    video.currentTime = (pending - 0.5) / count * video.duration;
    pending = null;
  }
  function step(frame) {
    video.pause();
    const first = pending === null;
    pending = Math.min(count, Math.max(1, frame));
    display(pending);
    if (video.readyState >= 1) seek();
    else if (first) { video.preload = 'auto'; video.load(); }
  }
  function fallback() {
    player.closest('dialog')?.close();
    video.controls = true;
    bar.remove();
  }
  play.onclick = video.onclick = () => {
    if (video.controls) return;
    if (video.paused) video.play().catch(error => { if (error.name !== 'AbortError') fallback(); });
    else video.pause();
  };
  prev.onclick = () => step(range.valueAsNumber - 1);
  next.onclick = () => step(range.valueAsNumber + 1);
  range.oninput = () => step(range.valueAsNumber);
  // Keep the same video and the same frame when expanding, including in
  // embedded browsers that don't grant fullscreen access.
  full.onclick = () => {
    const open = player.closest('dialog');
    if (open) { open.close(); return; }
    const dialog = document.createElement('dialog');
    dialog.className = 'clip-dialog';
    dialog.setAttribute('aria-label', video.getAttribute('aria-label'));
    const placeholder = document.createElement('span');
    placeholder.style.display = 'block';
    placeholder.style.height = player.offsetHeight + 'px';
    player.before(placeholder);
    document.body.append(dialog);
    const move = (parent, before, label) => {
      const playing = !video.paused;
      if (parent.moveBefore) parent.moveBefore(player, before);
      else parent.insertBefore(player, before);
      full.title = label;
      full.setAttribute('aria-label', label);
      if (playing && video.paused) video.play().catch(() => { play.textContent = 'Play'; });
    };
    move(dialog, null, 'Close enlarged video');
    dialog.showModal();
    full.focus();
    dialog.onclose = () => {
      move(placeholder.parentElement, placeholder, 'Expand video');
      placeholder.remove();
      dialog.remove();
      full.focus({preventScroll:true});
    };
  };
  video.onloadedmetadata = seek;
  video.onplay = () => { play.textContent = 'Pause'; };
  video.onpause = () => { play.textContent = 'Play'; };
  video.onerror = fallback;
  if (video.requestVideoFrameCallback) {
    const update = (_, {mediaTime}) => {
      if (!video.seeking) sync(mediaTime, true);
      video.requestVideoFrameCallback(update);
    };
    video.requestVideoFrameCallback(update);
  } else video.ontimeupdate = () => sync(video.currentTime);
  // The poster shows the middle frame from the original animation.
  display(Math.floor(count / 2) + 1);
  video.after(bar);
  video.controls = false;
}

const visibleClips = new IntersectionObserver(entries => {
  for (const {target, isIntersecting} of entries) {
    if (!isIntersecting && !target.paused) target.pause();
  }
});
document.querySelectorAll('.doc-clip video').forEach(video => {
  if (video.dataset.frames) enhance(video);
  visibleClips.observe(video);
});
