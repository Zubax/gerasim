// Icons for the buttons; 24 by 24, drawn with lines of the current text color.

const ICONS = {
  import: '<path d="M12 3v11M8 10l4 4 4-4M4 15v4a1 1 0 0 0 1 1h14a1 1 0 0 0 1-1v-4"/>',
  open: '<path d="M3 19V5.500a1 1 0 0 1 1-1h5l2 2.500h8a1 1 0 0 1 1 1V10M3 19l3-9h15.500l-3 9z"/>',
  save: '<path d="M4 5a1 1 0 0 1 1-1h11.500L20 7.500V19a1 1 0 0 1-1 1H5a1 1 0 0 1-1-1zM8 4v5h7V4M7.500 20v-6.500h9V20"/>',
  coaxial: '<circle cx="12" cy="12" r="7.5"/><circle cx="12" cy="12" r="3.2"/><path d="M12 1.5v3M12 19.5v3M1.5 12h3M19.5 12h3"/>',
  coplanar: '<path d="M12 7H4v10h8M12 9.5h7.5v5H12"/><path d="M12 2v20" stroke-dasharray="3 2.2"/>',
  parallel: '<path d="M4.5 20l8-16M11.5 20l8-16"/>',
  lock: '<rect x="5" y="11" width="14" height="9.5" rx="1.5"/><path d="M8 11V8a4 4 0 0 1 8 0v3M12 15v2"/>',
  pause: '<path d="M8.5 5v14M15.5 5v14"/>',
  play: '<path d="M7.5 4.5v15l12-7.5z"/>',
  contacts: '<path d="M3 18h18"/><circle cx="12" cy="11" r="7"/><circle cx="12" cy="18" r="2" fill="currentColor"/>',
  fit: '<path d="M4 9V4h5M15 4h5v5M20 15v5h-5M9 20H4v-5"/><rect x="9" y="9" width="6" height="6"/>',
  help: '<circle cx="12" cy="12" r="9"/><path d="M9.5 9.7a2.5 2.5 0 1 1 3.6 2.2c-.8.4-1.1.9-1.1 1.8M12 16.8v.3"/>',
  pin: '<path d="M9 3.5h6l-.8 6 2.8 3.5H7l2.8-3.5zM12 13v7.5"/>',
  hide: '<path d="M2.5 12s3.5-6.5 9.5-6.5 9.5 6.5 9.5 6.5-3.5 6.5-9.5 6.5S2.5 12 2.5 12z"/><circle cx="12" cy="12" r="2.8"/>',
  remove: '<path d="M4.5 6.5h15M9.5 6V4h5v2M6.5 6.5l1 13.5h9l1-13.5M10 10.5v6M14 10.5v6"/>',
  flip: '<path d="M4.5 10a8 8 0 0 1 14-3l1.5 1.7M20 4v5h-5M19.5 14a8 8 0 0 1-14 3L4 15.300M4 20v-5h5"/>',
};

export type IconName = keyof typeof ICONS;

export function icon(name: IconName): SVGSVGElement {
  const template = document.createElement("template");
  template.innerHTML = `<svg viewBox="0 0 24 24" class="icon" aria-hidden="true">${ICONS[name]}</svg>`;
  return template.content.firstChild as SVGSVGElement;
}
