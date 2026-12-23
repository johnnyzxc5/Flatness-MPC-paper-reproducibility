"""Draw again the pictures of the lessons and save them in tutorials/images."""
from pathlib import Path
import runpy
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

here = Path(__file__).resolve().parent
sys.path.insert(0, str(here))
for lesson in sorted(here.glob("lesson*.py")):
    print(f"\n===== {lesson.name} =====")
    runpy.run_path(str(lesson), run_name="__main__")
    for number in plt.get_fignums():
        figure = plt.figure(number)
        figure.savefig(here / "images" / f"{figure.get_label()}.png", dpi=130, facecolor="white",
                       metadata={"Software": None})
        plt.close(figure)
