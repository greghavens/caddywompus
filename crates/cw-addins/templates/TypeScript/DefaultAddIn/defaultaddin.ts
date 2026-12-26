// A new TypeScript add-in: `run` is called when it starts and `stop` when it stops.

import { cw } from "@cw/fusion";

export function run(_context: string): void {
  cw.core.Application.get().userInterface.messageBox("The add-in started.");
}

export function stop(_context: string): void {
  cw.core.Application.get().userInterface.messageBox("The add-in stopped.");
}

// The host evaluates the module at top level; this starts the program.
run("");
