import ipaddress
import tomllib
from pathlib import Path
from typing import Annotated, Literal
from urllib.parse import urlsplit

from pydantic import BaseModel, ConfigDict, Field, StringConstraints, field_validator, model_validator

RobotID = Annotated[str, StringConstraints(pattern=r"^[a-z][a-z0-9_-]{0,39}$")]
SkillID = Annotated[str, StringConstraints(pattern=r"^[a-z][a-z0-9_-]{0,79}$")]


class Endpoint(BaseModel):
    model_config = ConfigDict(extra="forbid")
    id: RobotID
    origin: str

    @field_validator("origin")
    @classmethod
    def loopback_origin(cls, origin: str) -> str:
        parsed = urlsplit(origin)
        if (
            parsed.scheme != "http"
            or parsed.hostname is None
            or parsed.port is None
            or not 1 <= parsed.port <= 65535
            or not ipaddress.ip_address(parsed.hostname).is_loopback
            or origin != f"http://{parsed.netloc}"
            or parsed.username is not None
        ):
            raise ValueError("expected a numeric loopback HTTP origin with an explicit port")
        return origin


class GoRinoSim(Endpoint):
    kind: Literal["gorino-sim"]
    allowed_skills: frozenset[SkillID] = frozenset()


class CerberusShoulder(Endpoint):
    kind: Literal["cerberus-shoulder"]


class FleetConfig(BaseModel):
    model_config = ConfigDict(extra="forbid")
    robots: list[Annotated[GoRinoSim | CerberusShoulder, Field(discriminator="kind")]]

    @model_validator(mode="after")
    def unique_robots(self) -> "FleetConfig":
        if len({robot.id for robot in self.robots}) != len(self.robots):
            raise ValueError("robot IDs must be unique")
        return self

    @classmethod
    def load(cls, path: Path) -> "FleetConfig":
        with path.open("rb") as file:
            return cls.model_validate(tomllib.load(file))
