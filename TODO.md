# To do

- Speed up the simulation further.
- Bug: dragging one part moves others that are not in contact with it. An assembly with a motor block, two rods, and other
  parts was divided; the motor block had been taken away from the rest and was held by its corner, and the two rods, which
  were far from it, were pulled as well. To find out: whether something invisible is between them (hidden parts still
  collide), a stale contact or friction force, or a mate.
