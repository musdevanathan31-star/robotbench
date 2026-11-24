# technik

A Python library that renders LEGO Technic and SPIKE Prime models from LDraw files. Later milestones add an assembly language for LLMs, mechanism animation and SPIKE Prime word-block programs. See [PLAN.md](PLAN.md) for the full plan.

## Setup

You need [uv](https://docs.astral.sh/uv/) and a GPU with Vulkan, DirectX 12 or Metal drivers. The project uses Python 3.13, which uv installs for you.

```
uv sync
uv run technik ldraw fetch
```

`ldraw fetch` downloads the official LDraw library (`complete.zip`, about 147 MB) into your cache folder and indexes it. On Windows the cache is `%LOCALAPPDATA%\technik\Cache`. Set `TECHNIK_CACHE` to put it somewhere else, or set `LDRAW_DIR` to use an LDraw library you've already unpacked. Add `--unofficial` to also fetch the unofficial library (`ldrawunf.zip`, about 91 MB), which has parts that haven't been released yet.

## Rendering

```
uv run technik render tests/data/omr/42037-1.mpd -o out/42037.png
```

Options:

| Option | Default | Effect |
|---|---|---|
| `--view` | `iso` | `iso`, `iso-back`, `front`, `back`, `left`, `right`, `top` or `bottom` |
| `--size` | `1280x960` | Image size in pixels |
| `--perspective` | off | Perspective camera instead of orthographic |
| `--no-edges` | edges on | Leave out the outlines |
| `--cables` | off | Show the coiled cables on SPIKE and Powered Up electronics |
| `--timing` | off | Print the time spent loading, building meshes, building the scene and rendering |

The renderer flattens each part once and caches it as an `.npz` file, so the first render of a model with new parts takes longer. A 498-part model (42037) renders in about 3.5 s on an RTX A1000 laptop GPU with a warm cache, and about 2 s of that is GPU setup.

From Python:

```python
from technik.ldraw import model
from technik.render.offscreen import render_model, save_png

m = model.load("tests/data/omr/42075-1.mpd")
save_png(render_model(m, view="front", size=(800, 600)), "out/front.png")
```

## Tests

```
uv run pytest
```

Tests that need the LDraw library skip when it isn't in the cache, and render tests skip when there's no GPU. Golden images live in `tests/data/golden`. If a renderer change alters them on purpose, run the tests with `TECHNIK_UPDATE_GOLDEN=1`, check the new images by eye, and commit them. Each run writes its renders to `tests/output` so you can compare them with the golden images.

## License

The code is under the Apache License 2.0. See [NOTICE](NOTICE) for the LDraw library and test model attributions.

LEGO is a trademark of the LEGO Group, which does not sponsor or endorse this project.
