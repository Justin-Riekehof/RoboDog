"""The show page: a small set of cute tricks and a stage to perform them on.

`tricks` is pure data, `stage` is the one place that performs them, `webui`
draws. Anything that later wants to trigger a trick (a moderated chat queue,
ROADMAP M9) calls `Stage.perform` with a trick id and gets nothing beyond it.
"""

from robodog.show.stage import Stage
from robodog.show.tricks import TRICKS, Trick

__all__ = ["TRICKS", "Stage", "Trick"]
