# MaterialX data libraries

Node definitions, node graphs and shader-generator implementations loaded with every
MaterialX document.

- `stdlib`, `pbrlib`, `bxdf`, `cmlib`, `nprlib`, `lights`, `targets`, `mdl`: the standard
  MaterialX libraries, unmodified, under the Apache License 2.0 (`../LICENSE`,
  `../THIRD-PARTY.md`).
- `cwlib`: our node library, namespace `cw`.
  - `cwlib_defs.mtlx`, `cwlib_ng.mtlx`: texture nodes (`bitmap`, `bitmap_remap`, `normal_map`,
    `height_map`), the layered surface nodes (`metal`, `opaque`, `transparent`, `layered`,
    `glazing`) and their `standard_surface` graphs, `backface_util`, `token_node`.
  - `cwlib_tr_ng.mtlx`: translations of the surface and texture nodes to `UsdPreviewSurface`.
  - `cwlib_legacy_defs.mtlx`, `cwlib_legacy_ng.mtlx`: the legacy class nodes (`legacy_*`) and
    procedural textures.
  - `cw_colorcorrect.mtlx`: colour correction.
  - `genglsl`, `genosl`, `genmdl`: implementations of `backface_util`.

`load_order.txt` lists the documents in the order they are loaded.
