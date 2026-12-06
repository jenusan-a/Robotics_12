"""Rear-axle-referenced vehicle footprint."""

from dataclasses import dataclass


@dataclass(frozen=True)
class Footprint:
    back: float
    front: float
    half_width: float
    parked_half_width: float

    @classmethod
    def from_robot(cls, robot):
        center = robot["wheelbase_m"]/2+robot["footprint_center_offset_m"][0]
        half_length = robot["footprint_size_m"][0]/2
        return cls(center-half_length, center+half_length,
                   robot["steered_envelope_width_m"]/2, robot["footprint_size_m"][1]/2)

    def bounds(self, margin=0.0, parked=False):
        width = self.parked_half_width if parked else self.half_width
        return self.back-margin, self.front+margin, width+margin
