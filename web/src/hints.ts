// Tells what can be done with the selection.

import { isMove, openBodies, splitLabel } from "./actions.ts";
import { bodiesOf, canDivide, partSet, selection } from "./app.ts";

/** Nothing if nothing is selected; `isPicked` tells that this has been done by a click in the view, and not in the panel. */
export function describeSelection(isPicked: boolean): string {
  const parts = partSet(selection.values());
  const bodies = bodiesOf(parts);
  const [body] = bodies;
  if (!body) return "";
  const isPart = openBodies(parts).length > 0;
  const split = splitLabel(parts);
  const [item] = selection.values();
  const isGroup = isPart ? selection.size === 1 && item!.source.children[item!.node]!.length > 0 : canDivide(body);
  const isOne = bodies.length === 1;
  const hints = [
    isPicked && isOne && isGroup && "Click again: one level deeper",
    `Ctrl+click: select more ${isPart ? "parts" : "bodies"}`,
    !isOne && (isMove(parts) ? "Shift+G: move the parts to the other body" : `Shift+G: glue the ${isPart ? "parts" : "bodies"}`),
    split && `P: ${split.toLowerCase()}`,
    isOne && !isPart && (body.fixed ? "L: unfix" : "Shift+click: pick up"),
  ];
  return hints.filter(Boolean).join(" · ");
}
