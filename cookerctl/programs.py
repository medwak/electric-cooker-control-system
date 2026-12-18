"""Cooking programs: target plate/pot temperature profiles."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class Stage:
    name: str
    target_c: float
    duration_s: float  # 0 = hold until the program is stopped


@dataclass(frozen=True)
class Program:
    name: str
    description: str
    stages: tuple[Stage, ...]


PROGRAMS: dict[str, Program] = {
    "warm": Program("warm", "Keep food warm", (Stage("warm", 65, 0),)),
    "simmer": Program("simmer", "Gentle simmer for 30 min",
                      (Stage("simmer", 92, 30 * 60), Stage("warm", 65, 0))),
    "boil": Program("boil", "Bring to a boil and hold for 10 min",
                    (Stage("boil", 100, 10 * 60), Stage("warm", 65, 0))),
    "rice": Program("rice", "Rice: boil, simmer, then keep warm",
                    (Stage("boil", 100, 5 * 60),
                     Stage("simmer", 92, 15 * 60),
                     Stage("warm", 65, 0))),
    "stew": Program("stew", "Slow stew for 2 hours",
                    (Stage("brown", 140, 10 * 60),
                     Stage("stew", 95, 110 * 60),
                     Stage("warm", 65, 0))),
    "fry": Program("fry", "Frying at 180C for 20 min",
                   (Stage("fry", 180, 20 * 60),)),
}
