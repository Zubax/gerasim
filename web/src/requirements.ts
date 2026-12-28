// Without this, there is no shared memory and nothing would work. This has to be loaded before the rest.

import { toast } from "./ui.ts";

if (!crossOriginIsolated) {
  const message = "Cannot start: HTTPS and cross-origin isolation are required";
  toast(message, "fatal");
  throw new Error(message);
}
