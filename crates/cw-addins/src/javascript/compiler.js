// This isolate receives only a source reader. No application bindings or
// program code are evaluated here.
(function compile(entry, read) {
    const options = {
        module: ts.ModuleKind.ESNext, target: ts.ScriptTarget.ES2020,
        moduleResolution: ts.ModuleResolutionKind.Bundler,
        strict: false, allowJs: true, checkJs: true, skipLibCheck: true,
        noEmitOnError: false, sourceMap: true, outDir: '/output',
        lib: ['lib.es2020.d.ts', 'lib.dom.d.ts'],
    };
    const declarations = '/host.d.ts';
    const cache = new Map([[declarations, [
        'declare const cw: any, process: any;',
        'declare module "@cw/*";',
        'declare module "fs";',
        'declare module "fs/promises";',
    ].join('\n')]]);
    function source(path) {
        path = ts.normalizePath(path);
        if (!cache.has(path)) cache.set(path, read(path));
        return cache.get(path);
    }
    const config = read('/work/tsconfig.json');
    if (config !== undefined) {
        const parsed = ts.parseConfigFileTextToJson('tsconfig.json', config);
        const local = parsed.config?.compilerOptions;
        if (local?.paths) options.paths = local.paths;
        if (local?.baseUrl || local?.paths)
            options.baseUrl = ts.resolvePath('/work', local.baseUrl || '.');
    }
    const files = Object.create(null);
    const links = Object.create(null);
    const host = {
        getCurrentDirectory: () => '/work',
        getCanonicalFileName: name => name,
        getDefaultLibFileName: () => '/lib/lib.d.ts',
        useCaseSensitiveFileNames: () => true,
        getNewLine: () => '\n',
        fileExists: path => source(path) !== undefined,
        readFile: source,
        getSourceFile(path, version) {
            const text = source(path);
            if (text !== undefined) return ts.createSourceFile(path, text, version);
        },
        resolveModuleNames(names, from) {
            const imports = links[from] ??= Object.create(null);
            return names.map(name => {
                const resolved = ts.resolveModuleName(name, from, options, host).resolvedModule;
                if (resolved) imports[name] = resolved.resolvedFileName;
                return resolved;
            });
        },
        writeFile(path, text, _bom, _error, inputs) {
            const original = inputs?.[0]?.fileName;
            if (!original) return;
            const output = files[original] ??= {};
            if (path.endsWith('.map')) {
                output.locations = [];
                for (const location of ts.decodeMappings(JSON.parse(text).mappings)) {
                    if (location.sourceIndex === 0) output.locations.push([
                        location.generatedLine+1, location.generatedCharacter+1,
                        location.sourceLine+1, location.sourceCharacter+1
                    ]);
                }
            }
            else output.code = text;
        },
    };
    const program = ts.createProgram([entry, declarations], options, host);
    const diagnostics = ts.getPreEmitDiagnostics(program);
    const errors = diagnostics.concat(program.emit().diagnostics)
        .filter(d => d.category === ts.DiagnosticCategory.Error)
        .map(d => {
            let where = '';
            if (d.file && d.start !== undefined) {
                const pos = d.file.getLineAndCharacterOfPosition(d.start);
                where = d.file.fileName.replace(/^\/work\//, '') + ' (' +
                    (pos.line+1) + ',' + (pos.character+1) + '): ';
            }
            return where + 'TS' + d.code + ': ' + ts.flattenDiagnosticMessageText(d.messageText, '\n');
        });
    return JSON.stringify({files, links, errors});
})
