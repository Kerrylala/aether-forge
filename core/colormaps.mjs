/**
 * Scientific Perceptual Colormap Lookup Tables (256-entry RGBA Uint32 / Uint8Clamped)
 * Precomputed for zero-allocation 60FPS typed-array pixel blitting.
 */

function lerpStops(stops, t) {
  const clamped = t < 0 ? 0 : t > 1 ? 1 : t;
  const scaled = clamped * (stops.length - 1);
  const idx = Math.min(Math.floor(scaled), stops.length - 2);
  const frac = scaled - idx;
  const a = stops[idx];
  const b = stops[idx + 1];
  return [
    Math.round(a[0] + (b[0] - a[0]) * frac),
    Math.round(a[1] + (b[1] - a[1]) * frac),
    Math.round(a[2] + (b[2] - a[2]) * frac),
  ];
}

const PALETTES = {
  // High-contrast fluid velocity / kinetic energy (Deep Navy -> Cyan -> Emerald -> Amber -> White-Gold)
  turbo: [
    [13, 18, 38],
    [24, 58, 122],
    [18, 132, 199],
    [26, 198, 179],
    [118, 228, 112],
    [232, 212, 62],
    [250, 128, 38],
    [224, 38, 42],
    [255, 220, 220],
  ],
  // Thermal field (Cryo Blue -> Deep Indigo -> Crimson -> Orange -> Incandescent White)
  thermal: [
    [10, 22, 54],
    [28, 55, 115],
    [78, 32, 118],
    [152, 28, 92],
    [214, 62, 38],
    [248, 138, 22],
    [254, 214, 82],
    [255, 250, 230],
  ],
  // Diverging vorticity / pressure field (Electric Cyan-Blue <- Slate Dark -> Fiery Coral-Red)
  vorticity: [
    [36, 198, 255],
    [28, 112, 210],
    [24, 42, 82],
    [16, 20, 28],
    [86, 26, 36],
    [214, 54, 48],
    [255, 188, 66],
  ],
  // Diverging pressure coefficient Cp
  coolwarm: [
    [42, 92, 218],
    [88, 152, 238],
    [164, 204, 242],
    [28, 34, 46],
    [238, 156, 132],
    [224, 78, 62],
    [178, 22, 38],
  ],
  // Von Mises Stress / Strain Energy (Slate -> Teal -> Lime -> Orange -> Magenta Peak)
  stress: [
    [15, 20, 28],
    [22, 68, 118],
    [18, 148, 156],
    [88, 208, 108],
    [238, 198, 46],
    [246, 92, 34],
    [255, 48, 138],
  ],
};

export const LUTS = {};

for (const [name, stops] of Object.entries(PALETTES)) {
  const rgb = new Uint8Array(256 * 3);
  for (let i = 0; i < 256; i++) {
    const [r, g, b] = lerpStops(stops, i / 255);
    rgb[i * 3] = r;
    rgb[i * 3 + 1] = g;
    rgb[i * 3 + 2] = b;
  }
  LUTS[name] = rgb;
}

export function sampleColormap(name, t) {
  const lut = LUTS[name] || LUTS.turbo;
  const idx = (t <= 0 ? 0 : t >= 1 ? 255 : (t * 255) | 0) * 3;
  return [lut[idx], lut[idx + 1], lut[idx + 2]];
}
