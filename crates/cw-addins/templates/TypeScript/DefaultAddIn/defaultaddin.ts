// A new TypeScript add-in: its top-level code runs when it starts, `stop` when it stops.

const app = cw.core.Application.get();
app.log("The add-in started.");

export function stop(): void {
  app.log("The add-in stopped.");
}
