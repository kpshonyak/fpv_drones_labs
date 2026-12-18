from abc import ABC, abstractmethod
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from ..mission_node import MissionNode


class StateHandler(ABC):
    """Обробник одного стану (каркас з лабораторної роботи 2)."""

    @abstractmethod
    def handle(self, node: 'MissionNode') -> None:
        pass
