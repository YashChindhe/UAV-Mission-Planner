"""Commander Intent Parser: uses local Ollama (or OpenRouter) to translate
natural-language tactical orders into structured waypoints & NFZ polygons.
"""

import json
import os
import re
import urllib.request
from langchain_openai import ChatOpenAI
from pydantic import BaseModel
from agents.llm import get_llm


class ParsedMissionIntent(BaseModel):
    waypoints_ned: list[tuple[float, float, float]]
    nfz_polygons: list[list[tuple[float, float]]]
    obstacles_ned: list[tuple[float, float, float, float]] = []
    summary: str
    used_llm: bool = False
    valid: bool = True
    error: str | None = None


DEFAULT_INTENT = ParsedMissionIntent(
    waypoints_ned=[
        (0.0, 0.0, -5.0),
        (12.0, 0.0, -5.0),
        (12.0, 12.0, -5.0),
        (0.0, 12.0, -5.0),
        (0.0, 0.0, -5.0),
    ],
    nfz_polygons=[[(4.0, 4.0), (8.0, 4.0), (8.0, 8.0), (4.0, 8.0)]],
    summary="Default tactical recon square with central radar NFZ.",
    used_llm=False,
)


def _detect_ollama_model() -> str | None:
    """Query local Ollama /api/tags to find an installed model."""
    try:
        with urllib.request.urlopen("http://localhost:11434/api/tags", timeout=1.5) as resp:
            data = json.loads(resp.read().decode("utf-8"))
            models = data.get("models", [])
            if models:
                return models[0]["name"]
    except Exception:
        pass
    return None


def parse_commander_intent(order_text: str, allow_default: bool = False) -> ParsedMissionIntent:
    """Parse natural-language commander intent via LLM; fail-closed unless allow_default=True."""
    if not order_text.strip():
        if allow_default:
            return DEFAULT_INTENT
        return ParsedMissionIntent(
            waypoints_ned=[],
            nfz_polygons=[],
            summary="Empty commander order rejected.",
            used_llm=False,
            valid=False,
            error="Empty order_text",
        )

    prompt = (
        "Convert this tactical UAV order into JSON with keys: "
        '"waypoints_ned" (list of [N, E, D] floats, D negative for altitude), '
        '"nfz_polygons" (list of polygons, each a list of [N, E] points), '
        '"obstacles_ned" (optional list of 3D obstacle spheres [N, E, D, radius_m]), '
        'and "summary" (short string). Return ONLY valid JSON.\n\n'
        f"Order: {order_text}"
    )

    last_err = ""
    try:
        llm = get_llm(temperature=0.0)
        try:
            resp = llm.invoke(prompt)
        except Exception:
            # Auto-detect installed Ollama model if default model name isn't pulled
            detected = _detect_ollama_model()
            if not detected:
                raise
            llm = ChatOpenAI(
                base_url=os.getenv("LLM_BASE_URL", "http://localhost:11434/v1"),
                api_key=os.getenv("LLM_API_KEY", "ollama"),
                model=detected,
                temperature=0.0,
            )
            resp = llm.invoke(prompt)

        raw = resp.content if isinstance(resp.content, str) else str(resp.content)
        match = re.search(r"\{.*\}", raw, re.DOTALL)
        if match:
            data = json.loads(match.group(0))
            return ParsedMissionIntent(
                waypoints_ned=[tuple(map(float, w)) for w in data["waypoints_ned"]],
                nfz_polygons=[
                    [tuple(map(float, p)) for p in poly]
                    for poly in data.get("nfz_polygons", [])
                ],
                obstacles_ned=[
                    tuple(map(float, o)) for o in data.get("obstacles_ned", [])
                ],
                summary=str(data.get("summary", order_text)),
                used_llm=True,
            )
    except Exception as exc:
        last_err = str(exc)

    if allow_default:
        return ParsedMissionIntent(
            waypoints_ned=DEFAULT_INTENT.waypoints_ned,
            nfz_polygons=DEFAULT_INTENT.nfz_polygons,
            summary=f"Fallback ({last_err or 'no JSON'}) for: {order_text}",
            used_llm=False,
            valid=True,
        )
    return ParsedMissionIntent(
        waypoints_ned=[],
        nfz_polygons=[],
        summary=f"Order rejected (fail-closed): {last_err or 'invalid JSON'}",
        used_llm=False,
        valid=False,
        error=last_err or "Invalid JSON from LLM",
    )
