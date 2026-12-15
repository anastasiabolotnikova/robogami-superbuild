"""docimg.py RENDERS: copy the scene renders (render_scene.py outputs) into docs/img (cwd) and rebuild the home-page cards"""
import sys, numpy as np
from PIL import Image
S = sys.argv[1]
for src, dst in [("t1.png", "single_module_poses"), ("t2.png", "srl_assembled"), ("t3.png", "srl_on_user"),
                 ("t4.png", "workspace_on_user"), ("t5_pbvs.png", "scenario_cup"), ("t5_traj.png", "scenario_stirring"),
                 ("t5_hand.png", "scenario_handover"), ("leg_length_compare.png", "big_leg_length")]:
    im = Image.open(f"{S}/{src}").convert("RGB")
    if im.width > 1100: im = im.resize((1100, round(im.height * 1100 / im.width)), Image.LANCZOS)
    im.save(f"{dst}.png", optimize=True)
W, H, PAD = 1400, 432, 16  # cards are shown 10rem (~200 px) high: keep 2x for high-DPI screens
def trim(img):
    rgb = np.array(img.convert("RGB")); m = (rgb < 245).any(2); ys, xs = np.nonzero(m)
    return Image.fromarray(rgb[ys.min():ys.max() + 1, xs.min():xs.max() + 1])
def drop_text_rows(img):
    a = (np.array(img.convert("L")) < 245).any(1); i = np.argmax(a); j = i + np.argmax(~a[i:])
    return trim(img.crop((0, j, img.width, img.height)))
def fit(img):
    img = img.copy(); img.thumbnail((W - 2 * PAD, H - 2 * PAD), Image.LANCZOS)
    c = Image.new("RGB", (W, H), "white"); c.paste(img, ((W - img.width) // 2, (H - img.height) // 2)); return c
def side(imgs, gap=24):
    hh = max(i.height for i in imgs); imgs = [i.resize((int(i.width * hh / i.height), hh), Image.LANCZOS) for i in imgs]
    c = Image.new("RGB", (sum(i.width for i in imgs) + gap * (len(imgs) - 1), hh), "white"); x = 0
    for i in imgs: c.paste(i, (x, 0)); x += i.width + gap
    return c
def same_scale(img, n, gap):  # n panels side by side: trim each sideways, keep a shared height (same scale)
    rgb = np.array(img.convert("RGB")); w = rgb.shape[1] // n; ps = [rgb[:, k * w:(k + 1) * w] for k in range(n)]
    ms = [(p < 245).any(2) for p in ps]; ys = np.nonzero(np.any([m.any(1) for m in ms], 0))[0]
    crops = [p[ys.min():ys.max() + 1, np.nonzero(m.any(0))[0].min():np.nonzero(m.any(0))[0].max() + 1] for p, m in zip(ps, ms)]
    c = Image.new("RGB", (sum(x.shape[1] for x in crops) + gap * (n - 1), crops[0].shape[0]), "white"); x = 0
    for cr in crops: c.paste(Image.fromarray(cr), (x, 0)); x += cr.shape[1] + gap
    return c
hd = Image.open("scenario_handover.png").convert("RGB")
cards = {"card_change_module.png": trim(Image.open("big_leg_length.png")),
         "card_single_module.png": same_scale(Image.open(f"{S}/t1_card.png"), 3, 40),
         "card_assemble_srl.png": trim(Image.open("srl_assembled.png")),
         "card_srl_on_user.png": trim(Image.open("srl_on_user.png")),
         "card_workspace.png": trim(Image.open("workspace_on_user.png")),
         "card_scenarios.png": side([trim(Image.open("scenario_cup.png")), trim(Image.open("scenario_stirring.png")),
                                     drop_text_rows(trim(hd.crop((hd.width // 2, 0, hd.width, hd.height))))])}
for n, img in cards.items():
    rgb = np.array(fit(img)); m = (rgb < 245).any(2); ys, xs = np.nonzero(m); p = 6
    out = Image.fromarray(rgb[max(ys.min() - p, 0):ys.max() + p + 1, max(xs.min() - p, 0):xs.max() + p + 1])
    out.quantize(colors=128, method=Image.Quantize.MEDIANCUT).save(n, optimize=True)
print("done")
