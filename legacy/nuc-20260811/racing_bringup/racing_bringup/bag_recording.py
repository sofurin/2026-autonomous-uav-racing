from dataclasses import dataclass
from typing import Optional


@dataclass
class BagStopPolicy:
    stop_delay_s: float
    deadline_s: Optional[float] = None

    def observe_state(self, state: str, now_s: float) -> None:
        terminal_state = state.partition(":")[0].strip().lower()
        is_terminal = terminal_state in {"complete", "aborted"}
        if is_terminal and self.deadline_s is None:
            self.deadline_s = now_s + max(0.0, self.stop_delay_s)

    def should_stop(self, now_s: float) -> bool:
        return self.deadline_s is not None and now_s >= self.deadline_s
