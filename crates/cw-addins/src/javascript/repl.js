// Compile only the new input. Session declarations participate in type checking
// without evaluating previous lines (which may have side effects) a second time.
(function(history, read, input) {
  const session = '/repl/session.ts', tail = '/repl/input.ts', globals = '/repl/globals.d.ts';
  const help = /^\s*help\s*\(([\s\S]+)\)\s*;?\s*$/.exec(input);
  const code = help ? help[1].trim() : input;
  const sources = new Map([[session, history], [tail, code],
    [globals, 'declare const cw:any, process:any;']]);
  const options = {
    module:ts.ModuleKind.None, target:ts.ScriptTarget.ES2020, skipLibCheck:true,
    lib:['lib.es2020.d.ts','lib.dom.d.ts'], types:[]
  };
  function source(path) {
    if (!sources.has(path) && path.startsWith('/lib/')) sources.set(path,read(path));
    return sources.get(path);
  }
  const service = ts.createLanguageService({
    getCompilationSettings: () => options,
    getScriptFileNames: () => [session, tail, globals],
    getScriptVersion: () => '1',
    getScriptSnapshot(path) {
      const text = source(path);
      return text === undefined ? undefined : ts.ScriptSnapshot.fromString(text);
    },
    getCurrentDirectory: () => '/repl',
    getDefaultLibFileName: () => '/lib/lib.d.ts',
    readFile:source, fileExists: path => source(path) !== undefined,
  });
  const file = service.getProgram().getSourceFile(tail);
  function hasImport(node) {
    return ts.isImportDeclaration(node) || ts.isImportEqualsDeclaration(node) ||
      node.kind === ts.SyntaxKind.ImportKeyword || ts.forEachChild(node,hasImport);
  }
  if (hasImport(file)) return JSON.stringify({error:'Imports are unavailable in the TypeScript prompt'});
  const diagnostics = [...service.getSyntacticDiagnostics(tail), ...service.getSemanticDiagnostics(tail)]
    .filter(d => d.category === ts.DiagnosticCategory.Error);
  if (diagnostics.length) return JSON.stringify({error:diagnostics.map(d =>
    'TS'+d.code+': '+ts.flattenDiagnosticMessageText(d.messageText,'\n')).join('\n')});
  if (help) {
    let pos = code.length;
    while (pos && /[()\s;]/.test(code[pos-1])) --pos;
    const info = service.getQuickInfoAtPosition(tail, Math.max(pos-1,0));
    if (info) return JSON.stringify({help:[info.displayParts, info.documentation]
      .map(parts => ts.displayPartsToString(parts)).filter(Boolean).join('\n')});
    const checker = service.getProgram().getTypeChecker();
    const expr = file.statements[0]?.expression;
    return JSON.stringify({help:expr ? checker.typeToString(checker.getTypeAtLocation(expr)) : ''});
  }
  const js = service.getEmitOutput(tail).outputFiles.find(f => f.name.endsWith('.js'));
  return JSON.stringify({code:js?.text ?? ''});
})
