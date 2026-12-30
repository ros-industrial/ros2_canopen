// Fills the version menu. build_versions.py puts the list of versions in front of this code.
(function () {
  const menu = document.getElementById("other-versions");
  const base = document.currentScript.src;
  for (const [title, entries] of versions) {
    const group = document.createElement("dl");
    group.appendChild(document.createElement("dt")).textContent = title;
    for (const [name, label] of entries) {
      const link = document.createElement("a");
      link.href = new URL(name + "/index.html", base);
      link.textContent = label;
      group.appendChild(document.createElement("dd")).appendChild(link);
    }
    menu.appendChild(group);
  }
})();
