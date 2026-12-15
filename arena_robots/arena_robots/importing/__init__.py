"""Import of public robot descriptions: fetch with attribution, findings on what was fetched, unroll into a mesh submodule."""


class RobotImportError(RuntimeError):
    """A refused or failed import step, with what to do about it."""

    def __init__(self, message: str, hint: str | None = None) -> None:
        super().__init__(message)
        self.hint = hint
