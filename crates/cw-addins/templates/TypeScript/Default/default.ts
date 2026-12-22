// A new TypeScript script: `run` is called once when the script is started.

import { cw } from "@cw/fusion";

export function run(_context: string): void {
  const app = cw.core.Application.get();
  try {
    const message = `The active document is "${app.activeDocument.name}".`;
    app.userInterface.messageBox(message);
    cw.log(message);
  } catch (error) {
    const failure = `The script failed: ${error}`;
    cw.core.Application.log(failure);
    cw.log(failure);
  }
}

// The host evaluates the module at top level; this starts the program.
run("");
