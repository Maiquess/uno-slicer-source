const repository = "Maiquess/uno-slicer";
const tag = "v0.1.0-beta.1";
const releaseAssets = {
  macos: [
    ["UnoSlicer-beta.1-macOS-arm64.dmg", "Baixar DMG para Apple Silicon"],
    ["UnoSlicer-beta.1-macOS-x86_64.dmg", "Baixar DMG para Intel"],
  ],
  linux: [
    ["UnoSlicer-beta.1-Linux-x86_64.AppImage", "Baixar AppImage x86‑64"],
  ],
};

async function showAvailableDownloads() {
  const response = await fetch(`https://api.github.com/repos/${repository}/releases/tags/${tag}`);
  if (!response.ok) return;
  const release = await response.json();
  const available = new Set(release.assets.filter(asset => asset.state === "uploaded").map(asset => asset.name));
  for (const [platform, packages] of Object.entries(releaseAssets)) {
    const list = document.querySelector(`#${platform} .asset-list`);
    const buttons = [];
    for (const [file, label] of packages) {
      if (!available.has(file)) continue;
      const link = document.createElement("a");
      link.href = `https://github.com/${repository}/releases/download/${tag}/${file}`;
      link.className = "button asset-button";
      link.textContent = label;
      const item = document.createElement("li");
      item.append(link);
      buttons.push(item);
    }
    if (buttons.length) list.replaceChildren(...buttons);
  }
}

showAvailableDownloads().catch(() => {
  // The release page link also works if the public API is unavailable.
});
