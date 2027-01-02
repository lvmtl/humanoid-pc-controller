"""Export the same browser replay with an optional video toolchain."""

from io import BytesIO
from pathlib import Path
from tempfile import TemporaryDirectory

from .experiment import replay


def export(root, target, *, fps=10, speed=1.0, browser=None):
    target = Path(target)
    if target.suffix not in (".mp4", ".gif") or target.exists():
        raise ValueError("Choose a new .mp4 or .gif path")
    if not 1 <= fps <= 30 or not 0.25 <= speed <= 10:
        raise ValueError("Use 1 to 30 fps and 0.25 to 10 times playback speed")
    try:
        from PIL import Image
        from playwright.sync_api import sync_playwright
    except ImportError as exc:
        raise ValueError("Install the studio extra and a Chromium browser") from exc
    with TemporaryDirectory() as directory, sync_playwright() as driver:
        html = Path(directory) / "studio.html"
        replay(root, html)
        engine = driver.chromium.launch(executable_path=browser)
        try:
            page = engine.new_page(viewport={"width": 1120, "height": 800})
            page.goto(html.as_uri())
            duration = page.evaluate("duration")
            count = int(duration * fps / speed) + 1
            if target.suffix == ".gif" and count > 600:
                raise ValueError(
                    "Use a higher playback speed or lower fps for a GIF of at most 600 frames"
                )
            frames = []
            writer = None
            if target.suffix == ".mp4":
                import imageio_ffmpeg

                writer = imageio_ffmpeg.write_frames(
                    str(Path(directory) / "movie.mp4"),
                    (1120, 800),
                    fps=fps,
                    codec="libx264",
                    macro_block_size=1,
                )
                writer.send(None)
            try:
                for i in range(count + 1):
                    page.evaluate(
                        "value=>{t=Math.min(duration,value);draw()}", i * speed / fps
                    )
                    image = Image.open(BytesIO(page.screenshot())).convert("RGB")
                    if writer:
                        writer.send(image.tobytes())
                    else:
                        frames.append(image.quantize(colors=128))
            finally:
                if writer:
                    writer.close()
            if not writer:
                frames[0].save(
                    Path(directory) / "movie.gif",
                    save_all=True,
                    append_images=frames[1:],
                    duration=1000 / fps,
                    loop=0,
                )
            with target.open("xb") as stream:
                stream.write((Path(directory) / ("movie" + target.suffix)).read_bytes())
        finally:
            engine.close()
