// Keep the jump links, captions and video elements in source order. Only the
// comparison table is sorted, so filtering never reloads a player.
export function selectSkills(skills, query, category, key, ascending = true) {
  const clean = value => value.toLowerCase().replace(/[-_]+/g, ' ').trim();
  const words = clean(query).split(/\s+/);
  const matches = skills.filter(item => {
    if (category && item.category !== category) return false;
    const name = clean(item.skill);
    return words.every(word => name.includes(word)) || name.replaceAll(' ', '').includes(words.join(''));
  });
  if (!key) return matches;
  return matches.sort((a, b) => {
    // Only the pincer clips report gripper RMS. Keep missing measurements
    // at the end in both directions and distinguish them from a zero error.
    if (a[key] == null || b[key] == null) return Number(b[key] != null) - Number(a[key] != null);
    const order = key === 'skill' ? a.skill.localeCompare(b.skill) : a[key] - b[key];
    return ascending ? order : -order;
  });
}

function enhance(browser) {
  const filters = browser.querySelector('.skill-filters');
  const search = filters.querySelector('[type="search"]');
  const category = filters.querySelector('select');
  const compare = filters.querySelector('[type="checkbox"]');
  const count = filters.querySelector('[role="status"]');
  const reset = filters.querySelector('button');
  const index = browser.querySelector('nav');
  const table = browser.querySelector('table');
  const skills = [...index.querySelectorAll('a')].map(link => {
    const clip = document.getElementById(link.hash.slice(1)).closest('.skill-clip');
    const group = link.parentElement.parentElement;
    return {
      link, clip, group, section: clip.closest('.skill-group'),
      category: group.querySelector('b').textContent,
      skill: link.textContent, ...link.dataset,
    };
  });

  // Keep a common length scale for both positional errors across all filters.
  const maxCm = Math.max(...skills.flatMap(s => [s.hands, s.feet]));
  for (const item of skills) {
    const row = table.tBodies[0].insertRow();
    row.insertCell().append(item.link.cloneNode(true));
    for (const key of ['hands', 'feet', 'gripper']) {
      const cell = row.insertCell();
      if (item[key] == null) {
        cell.textContent = '—';
        cell.setAttribute('aria-label', 'Not measured');
      } else if (key === 'gripper') {
        cell.textContent = item[key] + '°';
      } else {
        cell.textContent = item[key] + ' cm';
        cell.style.setProperty('--length', (maxCm ? item[key] / maxCm * 100 : 0) + '%');
      }
    }
    item.row = row;
  }

  let key, ascending;
  function update() {
    const matches = selectSkills(skills, search.value, category.value, key, ascending);
    count.textContent = matches.length ? `${matches.length} of ${skills.length} skills` : 'No matching skills';
    reset.hidden = !search.value && !category.value;
    const groups = new Set(matches.map(item => item.group));
    for (const item of skills) {
      item.link.hidden = item.clip.hidden = !matches.includes(item);
      item.group.hidden = item.section.hidden = !groups.has(item.group);
    }
    index.hidden = compare.checked || matches.length === 0;
    table.hidden = !compare.checked || matches.length === 0;
    if (!table.hidden) table.tBodies[0].replaceChildren(...matches.map(item => item.row));
  }
  function clear() {
    category.value = search.value = '';
    update();
  }
  search.oninput = category.onchange = compare.onchange = update;
  reset.onclick = () => { clear(); search.focus(); };
  const columns = table.querySelectorAll('th button');
  for (const button of columns) {
    button.onclick = () => {
      ascending = key !== button.dataset.key || !ascending;
      key = button.dataset.key;
      for (const column of columns) {
        column.parentElement.removeAttribute('aria-sort');
        column.querySelector('span').textContent = '↕';
      }
      button.parentElement.setAttribute('aria-sort', ascending ? 'ascending' : 'descending');
      button.querySelector('span').textContent = ascending ? '↑' : '↓';
      update();
    };
  }

  // TOC links and history navigation can target a clip or heading hidden by
  // the current filters. Restore the document before jumping to that target.
  function reveal(hash) {
    const target = document.getElementById(hash.slice(1));
    if (target?.closest('.skill-group[hidden], .skill-clip[hidden]')) {
      clear();
      target.scrollIntoView();
    }
  }
  window.addEventListener('hashchange', () => reveal(location.hash));
  document.addEventListener('click', event => {
    const link = event.target.closest('a[href^="#"]');
    if (link && link.hash === location.hash) reveal(link.hash);
  });
  filters.hidden = false;
  update();
  reveal(location.hash);
}

if (typeof document !== 'undefined') document.querySelectorAll('.skill-browser').forEach(enhance);
