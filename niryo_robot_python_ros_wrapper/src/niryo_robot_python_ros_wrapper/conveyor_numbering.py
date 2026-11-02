"""
Correspondence between the conveyor numbers exposed to users (ConveyorID.ID_1, ConveyorID.ID_2)
and the hardware ids used by the conveyor interface (TTL: 9, 10 ; CAN: 12, 13).

The correspondence is a fixed table, in both directions. It must never depend on the order
in which conveyors appear in the feedback list: that order changes when a conveyor is removed
and registered again.
"""
from typing import Iterable

from .ros_wrapper_enums import ConveyorID, ConveyorTTL, ConveyorCan

#: Logical numbers, in register/index order (used by Modbus).
CONVEYOR_NUMBERS = (ConveyorID.ID_1, ConveyorID.ID_2)

#: Hardware ids candidates for each number, in priority order (TTL first).
_NUMBER_TO_IDS = {
    ConveyorID.ID_1: (ConveyorTTL.ID_1.value, ConveyorCan.ID_1.value),
    ConveyorID.ID_2: (ConveyorTTL.ID_2.value, ConveyorCan.ID_2.value),
}

_ID_TO_NUMBER = {hw_id: number for number, hw_ids in _NUMBER_TO_IDS.items() for hw_id in hw_ids}


def conveyor_id_to_number(conveyor_id: int) -> ConveyorID:
    """
    Returns the conveyor number associated to a hardware id.

    :param conveyor_id: a hardware id (9, 10, 12 or 13)
    :raises ValueError: if the id is not a conveyor id
    """
    try:
        return _ID_TO_NUMBER[conveyor_id]
    except KeyError:
        raise ValueError(f'Conveyor ID {conveyor_id} is not a valid conveyor ID') from None


def conveyor_number_to_id(conveyor_number: ConveyorID, connected_ids: Iterable[int]) -> int:
    """
    Returns the hardware id driven by a conveyor number, among the connected ids.

    :param conveyor_number: ConveyorID.ID_1 or ConveyorID.ID_2
    :param connected_ids: hardware ids currently listed in the conveyor feedback
    :return: the hardware id, or ConveyorID.NONE.value if no connected id matches the number
    """
    connected_ids = set(connected_ids)
    for hw_id in _NUMBER_TO_IDS.get(conveyor_number, ()):
        if hw_id in connected_ids:
            return hw_id
    return ConveyorID.NONE.value
