// Icons for the buttons; 24 by 24, drawn with lines of the current text color.

const ICONS = {
  import: '<path d="M12 3v11M8 10l4 4 4-4M4 15v4a1 1 0 0 0 1 1h14a1 1 0 0 0 1-1v-4"/>',
  open: '<path d="M3 19V5.500a1 1 0 0 1 1-1h5l2 2.500h8a1 1 0 0 1 1 1V10M3 19l3-9h15.500l-3 9z"/>',
  save: '<path d="M4 5a1 1 0 0 1 1-1h11.500L20 7.500V19a1 1 0 0 1-1 1H5a1 1 0 0 1-1-1zM8 4v5h7V4M7.500 20v-6.500h9V20"/>',
  export: '<path d="M12 14V3M8 7l4-4 4 4M4 15v4a1 1 0 0 0 1 1h14a1 1 0 0 0 1-1v-4"/>',
  coaxial: '<circle cx="12" cy="12" r="7.5"/><circle cx="12" cy="12" r="3.2"/><path d="M12 1.5v3M12 19.5v3M1.5 12h3M19.5 12h3"/>',
  coplanar: '<path d="M12 7H4v10h8M12 9.5h7.5v5H12"/><path d="M12 2v20" stroke-dasharray="3 2.2"/>',
  parallel: '<path d="M4.5 20l8-16M11.5 20l8-16"/>',
  ball: '<circle cx="12" cy="9" r="5.500"/><path d="M4.500 10a7.500 7.500 0 0 0 15 0M12 17.500V22M12 14.500V9"/>',
  gear: '<circle cx="12" cy="12" r="6"/><circle cx="12" cy="12" r="1.800"/><path d="M12 6V2.500M12 18v3.500M6 12H2.500M18 12h3.500M7.800 7.800L5.300 5.300M16.200 16.200l2.500 2.500M7.800 16.200l-2.500 2.500M16.200 7.800l2.500-2.500"/>',
  belt: '<circle cx="6.500" cy="12" r="4"/><circle cx="18.500" cy="12" r="2.500"/><path d="M6.500 8l12 1.500M6.500 16l12-1.500"/>',
  rack: '<circle cx="12" cy="7.500" r="5"/><circle cx="12" cy="7.500" r="1"/><path d="M2.500 20.500v-4h3v-3h3v3h3v-3h3v3h3v-3h3v7z"/>',
  path: '<path d="M4 19c0-9 7-3 9-8s1-7 7-7"/><circle cx="4" cy="19" r="2"/><circle cx="20" cy="4" r="2"/>',
  glue: '<path d="M10 14a4.200 4.200 0 0 0 6 0l3.200-3.200a4.200 4.200 0 0 0-6-6L11.500 6.500"/><path d="M14 10a4.200 4.200 0 0 0-6 0l-3.200 3.200a4.200 4.200 0 0 0 6 6l1.700-1.700"/>',
  pause: '<path d="M8.5 5v14M15.5 5v14"/>',
  play: '<path d="M7.5 4.5v15l12-7.5z"/>',
  contacts: '<path d="M3 18h18"/><circle cx="12" cy="11" r="7"/><circle cx="12" cy="18" r="2" fill="currentColor"/>',
  fit: '<path d="M4 9V4h5M15 4h5v5M20 15v5h-5M9 20H4v-5"/><rect x="9" y="9" width="6" height="6"/>',
  help: '<circle cx="12" cy="12" r="9"/><path d="M9.5 9.7a2.5 2.5 0 1 1 3.6 2.2c-.8.4-1.1.9-1.1 1.8M12 16.8v.3"/>',
  bug: '<path d="M8 9.500a4 4 0 0 1 8 0v5.500a4 4 0 0 1-8 0zM8 11h8M12 11v8"/><path d="M9.500 6L8 3.500M14.500 6L16 3.500M8 13H4M16 13h4M8.200 9.500L5 7.500M15.800 9.500L19 7.500M8.300 16.500L5 19M15.700 16.500L19 19"/>',
  pin: '<path d="M9 3.5h6l-.8 6 2.8 3.5H7l2.8-3.5zM12 13v7.5"/>',
  hide: '<path d="M2.5 12s3.5-6.5 9.5-6.5 9.5 6.5 9.5 6.5-3.5 6.5-9.5 6.5S2.5 12 2.5 12z"/><circle cx="12" cy="12" r="2.8"/>',
  remove: '<path d="M4.5 6.5h15M9.5 6V4h5v2M6.5 6.5l1 13.5h9l1-13.5M10 10.5v6M14 10.5v6"/>',
  measure: '<path d="M3 16.500L16.500 3l4.500 4.500L7.500 21zM7 12.500l2 2M10 9.500l3 3M13 6.500l2 2"/>',
  cut: '<path d="M4 8.500l8-4.500 8 4.500v8L12 21l-8-4.500z"/><path d="M12 1.500v21" stroke-dasharray="3 2.2"/><path d="M12 9.500l3-1.700M12 13.500l6-3.400M12 17.500l6-3.400"/>',
  outline: '<path d="M12 3l8 4.500v9L12 21"/><path d="M12 3L4 7.500v9L12 21M12 3v18" stroke-dasharray="2.600 2.200"/>',
  bodies: '<rect x="3.500" y="3.500" width="10" height="10" fill="#f05656" stroke="none"/><rect x="10.500" y="10.500" width="10" height="10" fill="#37ee94" stroke="none"/><path d="M3.500 3.500h10v10h-10zM13.500 10.500h7v10h-10v-7"/>',
  edges: '<path d="M4 7.500l8-4.500 8 4.500v9L12 21l-8-4.500zM4 7.500l8 4.500 8-4.500M12 12v9"/>',
  grid: '<path d="M4 4h16v16H4zM9.300 4v16M14.700 4v16M4 9.300h16M4 14.700h16"/>',
  ortho: '<path d="M3.500 9h11.500v11.500H3.500zM9 3.500h11.500V15M3.500 9L9 3.500M15 9l5.500-5.500M15 20.500l5.500-5.500"/>',
  undo: '<path d="M8.500 4L4 8.500 8.500 13M4 8.500h10.500a5.500 5.500 0 0 1 0 11H8"/>',
  redo: '<path d="M15.500 4L20 8.500 15.500 13M20 8.500H9.500a5.500 5.500 0 0 0 0 11H16"/>',
  split: '<path d="M9 4H4v16h5zM15 4h5v7h-5zM15 14.500h5V20h-5z"/>',
  assembly: '<rect x="3.500" y="4" width="8" height="7"/><rect x="12.500" y="13" width="8" height="7"/><path d="M7.500 11v5.500h5"/>',
  body: '<path d="M4 7.500l8-4.500 8 4.500v9L12 21l-8-4.500zM4 7.500l8 4.500 8-4.500M12 12v9" fill="#cfe0ff"/>',
  solid: '<path d="M5.500 8.500l6.500-3.500 6.500 3.500v7L12 19l-6.500-3.500z"/>',
  flip: '<path d="M4.5 10a8 8 0 0 1 14-3l1.5 1.7M20 4v5h-5M19.5 14a8 8 0 0 1-14 3L4 15.300M4 20v-5h5"/>',
};

export type IconName = keyof typeof ICONS;

export function icon(name: IconName): SVGSVGElement {
  const template = document.createElement("template");
  template.innerHTML = `<svg viewBox="0 0 24 24" class="icon" aria-hidden="true">${ICONS[name]}</svg>`;
  return template.content.firstChild as SVGSVGElement;
}
