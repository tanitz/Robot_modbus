# web/vendor — pinned third-party browser libraries

Downloaded once with `curl` on 2026-11-19 and committed here. **No CDN is
referenced at run time**; the core serves these files from `web/vendor/`.
Do not edit them (except as listed under "Local changes") and do not add a
library without adding it to this table. Import them only through the paths
below (Preact / htm only through `web/js/lib.js`).

| Library | Version | File here | Source URL | SHA-256 of the downloaded file |
|---|---|---|---|---|
| three.js (ES module build) | 0.160.0 (r160) | `three/three.module.js` | https://cdn.jsdelivr.net/npm/three@0.160.0/build/three.module.js | `76dea8151bc9352aef3528b4262e249b2604f62543828328db978d060d61a495` |
| three.js OrbitControls | 0.160.0 | `three/addons/OrbitControls.js` | https://cdn.jsdelivr.net/npm/three@0.160.0/examples/jsm/controls/OrbitControls.js | `5a44a9e86a2a0fb11933eed69bc2cd33c76a496854c1aed6ed776efa87d7b064` |
| three.js STLLoader | 0.160.0 | `three/addons/STLLoader.js` | https://cdn.jsdelivr.net/npm/three@0.160.0/examples/jsm/loaders/STLLoader.js | `896d006a48b8f125385a485ccae154dadee801a953f0b45ceffe7ddd8a29ca93` |
| urdf-loader | 0.12.3 | `urdf-loader/URDFLoader.js` | https://cdn.jsdelivr.net/npm/urdf-loader@0.12.3/src/URDFLoader.js | `78e0ffe5edc0780a2885b1be9103fc40d8ca86c72946212db23c39b961e49bf2` |
| urdf-loader | 0.12.3 | `urdf-loader/URDFClasses.js` | https://cdn.jsdelivr.net/npm/urdf-loader@0.12.3/src/URDFClasses.js | `d5112785611d360b501e824a4811252a57a0a44b761138daa6a35041b06bd569` |
| htm + Preact standalone (htm 3.1.1 bundling Preact 10 + hooks) | 3.1.1 | `preact/htm-preact-standalone.module.js` | https://cdn.jsdelivr.net/npm/htm@3.1.1/preact/standalone.module.js | `72284e8e9079c87817145df1110f74e8a2aa040b2fc384922e18dfcb46fc1fd7` |
| IBM Plex Sans Thai 400/500/600/700, IBM Plex Mono 500/600 (web fonts, SIL OFL 1.1) | Google Fonts css2 2026-11-22 (Sans Thai v11, Mono v23) | `fonts/*.woff2` (16 files: Sans Thai thai / latin / latin-ext subsets, Mono latin / latin-ext) | https://fonts.googleapis.com/css2?family=IBM+Plex+Sans+Thai:wght@400;500;600;700&family=IBM+Plex+Mono:wght@500;600 (the woff2 files it lists on fonts.gstatic.com) | see "Fonts" below |

The checksums are of the files as downloaded, i.e. BEFORE the local changes
below; `three.module.js` and the htm/Preact bundle are byte-identical to the
download.

## Local changes (the only edits made to vendored files)

Bare module specifiers do not work without an import map or a bundler, so the
import paths were rewritten to relative paths:

| File | Change |
|---|---|
| `three/addons/OrbitControls.js` | `from 'three'` → `from '../three.module.js'` |
| `three/addons/STLLoader.js` | `from 'three'` → `from '../three.module.js'` |
| `urdf-loader/URDFClasses.js` | `from 'three'` → `from '../three/three.module.js'` |
| `urdf-loader/URDFLoader.js` | `from 'three'` → `from '../three/three.module.js'`; STLLoader import → `'../three/addons/STLLoader.js'`; the `ColladaLoader` import and the `.dae` branch of `defaultMeshLoader` were removed (this robot only has STL meshes; a `.dae` mesh now logs a warning); a three-line header comment says so |

## Exports

* `preact/htm-preact-standalone.module.js`: `h, html, render, Component,
  createContext, useState, useReducer, useEffect, useLayoutEffect, useRef,
  useImperativeHandle, useMemo, useCallback, useContext, useDebugValue,
  useErrorBoundary` (re-exported by `web/js/lib.js`).
* `three/three.module.js`: the whole `THREE` namespace as named exports.
* `three/addons/OrbitControls.js`: `{ OrbitControls }`;
  `three/addons/STLLoader.js`: `{ STLLoader }`.
* `urdf-loader/URDFLoader.js`: default export `URDFLoader`;
  `urdf-loader/URDFClasses.js`: `{ URDFRobot, URDFLink, URDFJoint, URDFMimicJoint, URDFVisual, URDFCollider }`.

## Licenses

`licenses/three.LICENSE` (MIT), `licenses/urdf-loader.LICENSE` (Apache-2.0),
`licenses/htm.LICENSE` (Apache-2.0), `licenses/preact.LICENSE` (MIT),
`licenses/ibm-plex.OFL.txt` (SIL Open Font License 1.1, IBM Plex fonts; from
https://github.com/IBM/plex/blob/master/LICENSE.txt).

## Fonts

Downloaded 2026-11-22 with `curl`, byte-identical (no local changes); used by the
`@font-face` rules at the top of `web/css/tokens.css` (with the same `unicode-range`
as Google's CSS, and line metrics overridden there for the Latin subsets). SHA-256:

```
18f641271b1393a07e1cc09e3528b1abcf4eb7294b454c8a3561d1455abb12c6  ibm-plex-mono-500-latin-ext.woff2
6e618344335cc436ffd25deba4f4cb5a60ca6c3a4832e67f236ca43922f74eea  ibm-plex-mono-500-latin.woff2
9203938fd230cf46d99e63f962b78fcdbe42dddf0937b64c69cb2c693916dc10  ibm-plex-mono-600-latin-ext.woff2
cecb8f0bc58b996a828bc0a23e2814e4acec33f0f531adf565c0248e242061e1  ibm-plex-mono-600-latin.woff2
20e71a8635466748fba07aa4dfd8ba2e2f00fb9480cf490357735a6101e2604f  ibm-plex-sans-thai-400-latin-ext.woff2
82ddd36544e4776857cce6ab26d0e509d10c1eeddf872c1b16f421489b0096a7  ibm-plex-sans-thai-400-latin.woff2
2d66381c26d32bf2a95bfe559d1a5ed5475fcdac3fa128e45a33301010d42056  ibm-plex-sans-thai-400-thai.woff2
5dd17f81b73f5d230276b51e671b6c1947f7b9e0310b4dc900e410baa35740e7  ibm-plex-sans-thai-500-latin-ext.woff2
50cf74f017a2d3a07154e829a48d259c52cb4c068e80bed3b75a3dbe024d7168  ibm-plex-sans-thai-500-latin.woff2
7e01c133031aba4ca902d81930096f0224d83f808014c1232016b49e0a7ecff6  ibm-plex-sans-thai-500-thai.woff2
1c5d96f1c642f4c6de3f79ea757212e728bf8d5c46599983f8f7115563d77491  ibm-plex-sans-thai-600-latin-ext.woff2
2a1bc932c82cf188c06d8f29797dd31bc0604229571e08f340d816aa9e4014b4  ibm-plex-sans-thai-600-latin.woff2
ea935955dc3bccb684f8fb772dbd429250dd0d3dfee9483995a3ee3456471df8  ibm-plex-sans-thai-600-thai.woff2
4f4de58fbe515539dbbf904f5790eacc406d6ba2f41ee91960be83379aee9a64  ibm-plex-sans-thai-700-latin-ext.woff2
ed45a51e88e4dac8cd8e0279327b96d3c899bb4c8a4acccd07f296c470284bba  ibm-plex-sans-thai-700-latin.woff2
0862e44c00761da16f929a078d2c6d5ed302b9eef84b143bc1c5a1c8a3a31878  ibm-plex-sans-thai-700-thai.woff2
```

## Also vendored (C++)

`third_party/nlohmann/json.hpp` and `json_fwd.hpp`: nlohmann/json **3.11.3**,
from https://github.com/nlohmann/json/releases/download/v3.11.3/json.hpp
(SHA-256 `9bea4c8066ef4a1c206b2be5a36302f8926f7fdc6087af5d20b417d0cf103ea6`)
and .../json_fwd.hpp
(SHA-256 `5cefbba751baf5243033fd894c70be9b37103d64b3d3a959e4173197d71137b9`);
license `third_party/nlohmann/LICENSE.MIT`.
