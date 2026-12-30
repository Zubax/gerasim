// Tells what can be done with the selection.

import { canSplit, partialBodies } from "./actions.ts";
import { bodiesOf, canDivide, partSet, selection } from "./app.ts";

/** Nothing if nothing is selected; `isPicked` tells that this has been done by a click in the view, and not in the panel. */
export function describeSelection(isPicked: boolean): string {
  const parts = partSet(selection.values());
  const bodies = bodiesOf(parts);
  const [body] = bodies;
  if (!body) return "";
  const isPart = partialBodies(parts).length > 0;
  const [item] = selection.values();
  const isGroup = isPart ? selection.size === 1 && item!.source.children[item!.node]!.length > 0 : canDivide(body);
  const isOne = bodies.length === 1;
  const hints = [
    isPicked && isOne && isGroup && "Click again: one level deeper",
    `Ctrl+click: select more ${isPart ? "parts" : "bodies"}`,
    !isOne && "Shift+G: glue the bodies",
    canSplit() && (isPart ? "P: split off" : "P: split"),
    isOne && !isPart && (body.fixed ? "L: unfix" : "Shift+click: pick up"),
  ];
  return hints.filter(Boolean).join(" · ");
}
