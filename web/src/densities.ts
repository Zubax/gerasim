// Densities of common materials.

/**
 * Typical values, kg/m³. All of them are different, so the material is known from the density and does not have to be
 * remembered.
 */
const DENSITIES: Record<string, Record<string, number>> = {
  Metals: {
    "Aluminum (6061)": 2700,
    "Aluminum (7075)": 2810,
    Brass: 8500,
    Bronze: 8800,
    "Cast iron": 7200,
    Copper: 8960,
    Gold: 19320,
    Lead: 11340,
    Magnesium: 1740,
    Nickel: 8900,
    Silver: 10490,
    "Solder (SAC305)": 7400,
    Steel: 7850,
    "Steel, electrical": 7650,
    "Steel, stainless (304, 316)": 8000,
    Tin: 7290,
    Titanium: 4510,
    "Titanium (Ti-6Al-4V)": 4430,
    Tungsten: 19250,
    Zinc: 7140,
    "Zinc alloy (Zamak)": 6600,
  },
  Plastics: {
    ABS: 1040,
    "Acetal, Delrin (POM)": 1410,
    "Acrylic (PMMA)": 1180,
    ASA: 1070,
    Epoxy: 1150,
    "Nylon (PA12)": 1010,
    "Nylon (PA6, PA66)": 1140,
    PEEK: 1310,
    PET: 1380,
    PETG: 1270,
    PLA: 1240,
    "Polycarbonate (PC)": 1200,
    "Polyethylene (HDPE)": 955,
    "Polyethylene (LDPE)": 920,
    "Polypropylene (PP)": 905,
    "Polystyrene (PS)": 1050,
    "Polystyrene foam (EPS)": 20,
    "Polystyrene foam (XPS)": 35,
    PVC: 1400,
    "Rubber, natural": 930,
    "Rubber, silicone": 1120,
    "Teflon (PTFE)": 2200,
    TPU: 1210,
  },
  Other: {
    Alumina: 3950,
    "Carbon fiber (CFRP)": 1600,
    Concrete: 2400,
    "Ferrite magnet": 4900,
    "Fiberglass (GFRP)": 1900,
    Glass: 2500,
    Granite: 2650,
    "Neodymium magnet": 7500,
    "PCB (FR-4)": 1850,
    Silicon: 2330,
    Zirconia: 6050,
  },
  Wood: {
    Balsa: 160,
    Beech: 720,
    Cork: 240,
    MDF: 750,
    Oak: 760,
    Pine: 510,
    "Plywood, birch": 680,
    Spruce: 450,
  },
};

export interface Material {
  group: string;
  name: string;
  density: number;
}

export const MATERIALS: Material[] = Object.entries(DENSITIES).flatMap(([group, all]) =>
  Object.entries(all).map(([name, density]) => ({ group, name, density })),
);

export function materialOf(density: number | undefined): Material | undefined {
  return MATERIALS.find((m) => density !== undefined && Math.abs(density / m.density - 1) < 1e-4);
}

function wordsOf(text: string): string[] {
  const known = text.toLowerCase().replace("aluminium", "aluminum").replace("fibre", "fiber").replaceAll("-", "");
  return known.split(/[^\p{L}\p{N}]+/u).filter(Boolean);
}

/**
 * The materials that have words beginning with all of the given ones, perhaps in the name of the group, and the one that is
 * the most likely to be meant, if any.
 */
export function findMaterials(text: string): { found: Material[]; likely: Material | undefined } {
  const words = wordsOf(text);
  const isIn = (list: string[]) => words.every((w) => list.some((l) => l.startsWith(w)));
  const found = MATERIALS.filter((m) => isIn(wordsOf(`${m.group} ${m.name}`)));
  const named = words.length ? found.filter((m) => isIn(wordsOf(m.name))) : [];
  const likely =
    named.find((m) => wordsOf(m.name).join() === words.join()) ??
    named.find((m) => words.every((w) => wordsOf(m.name).includes(w))) ??
    named[0] ??
    (found.length === 1 ? found[0] : undefined);
  return { found, likely };
}
