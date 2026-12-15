from enum import Enum


class Decision(str, Enum):
    LAND = "LAND"
    HOLD = "HOLD"


def parse_decision(response: str) -> Decision:
    """Accept only an explicit LAND or HOLD response."""

    answer = response.strip().upper()

    if answer == "LAND":
        return Decision.LAND

    if answer == "HOLD":
        return Decision.HOLD

    raise ValueError(f"Invalid AI decision: {response!r}")


def mock_llm(voltage: float, cells: int = 2) -> str:
    """Temporary simulator, NOT a real LLM."""

    per_cell = voltage / cells

    if per_cell <= 3.75:
        return "LAND"

    return "HOLD"


if __name__ == "__main__":
    for voltage in [8.2, 7.8, 7.5, 7.2]:
        response = mock_llm(voltage)
        decision = parse_decision(response)

        print(
            f"Battery: {voltage:.2f}V | "
            f"AI decision: {decision.value}"
        )