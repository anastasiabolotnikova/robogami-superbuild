# Render tools

Offscreen renders (matplotlib, URDF colours) used for the docs images and GIFs.
Inputs (recorded runs, scene specs) are in `~/research/archive/robogami_scratch_2026-12-14`.

**Step 1**: environment

```bash
source ~/.mc-rtc-venv/bin/activate
source ~/research/code/qp/workspace/install/setup_mc_rtc.sh
# extra python packages: trimesh numpy-stl matplotlib scipy pillow; plus ffmpeg
```

**Step 2**: docs images

```bash
A=~/research/archive/robogami_scratch_2026-12-14/doc_renders
for s in t1 t1_card t2 t3 t4 t5a t5b t5c; do MPLBACKEND=Agg python3 render_scene.py $A/$s.json; done
cd ../../docs/img && python3 ../../tools/render/docimg.py $A  # copies renders, rebuilds the cards
```

**Step 3**: small module closing its chains (`docs/img/robogami_small_close_chains.gif`)

```bash
mkdir -p /tmp/anim && cd /tmp/anim && MPLBACKEND=Agg python3 <this dir>/anim.py  # f_*.png in cwd
```

**Step 4**: assembly to tilt compensation story (`docs/img/robogami_story.gif`)

```bash
MPLBACKEND=Agg python3 story.py /tmp/story  # inputs default to the archive (PBVS run, story_runs/)
# STORY_EVERY=12 draws every 12th frame only (quick preview)
STORY_PERSON=female STORY_NO_TOUCH=1 MPLBACKEND=Agg python3 story.py /tmp/story_f  # female version (v_female); NO_TOUCH: end when the ball is offered
# STORY_FROM=650 redraws only from frame 650 on
# SPEED / F0 / F1 at the top of story.py set log playback speed and window
```

**Step 5**: frames to GIF

```bash
cd /tmp/story
ffmpeg -framerate 12 -i f_%04d.png -vf palettegen=max_colors=96 pal.png
ffmpeg -framerate 12 -i f_%04d.png -i pal.png -lavfi paletteuse=dither=none -loop 0 out.gif
```
