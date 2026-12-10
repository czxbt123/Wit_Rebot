import asyncio
import os
import signal

from backend.terminal import (
    PROJECT_PYTHON_BIN,
    REPOSITORY_ROOT,
    TerminalSession,
    TerminalRegistry,
    same_loopback_origin,
)


async def _read_until(session: TerminalSession, marker: str, timeout: float = 5.0) -> str:
    chunks: list[str] = []

    async def collect() -> str:
        while marker not in "".join(chunks):
            data = await session.read()
            if not data:
                break
            chunks.append(data.decode("utf-8", errors="replace"))
        return "".join(chunks)

    return await asyncio.wait_for(collect(), timeout)


def test_terminal_origin_requires_exact_loopback_web_origin():
    assert same_loopback_origin(
        "http://127.0.0.1:8088", "127.0.0.1:8088"
    )
    assert same_loopback_origin("http://localhost:8088", "localhost:8088")
    assert not same_loopback_origin("http://example.com", "127.0.0.1:8088")
    assert not same_loopback_origin(None, "127.0.0.1:8088")
    assert not same_loopback_origin(
        "http://127.0.0.1:8089", "127.0.0.1:8088"
    )


def test_terminal_pty_supports_cwd_interaction_and_interrupt():
    async def scenario() -> None:
        session = TerminalSession()
        session.start(columns=100, rows=30)
        pid = session.pid
        try:
            session.write("printf 'CWD:%s\\n' \"$PWD\"\n")
            output = await _read_until(session, f"CWD:{REPOSITORY_ROOT}")
            assert f"CWD:{REPOSITORY_ROOT}" in output

            if (PROJECT_PYTHON_BIN / "python").is_file():
                session.write("command -v python\n")
                assert str(PROJECT_PYTHON_BIN / "python") in await _read_until(
                    session, str(PROJECT_PYTHON_BIN / "python")
                )

            session.write("read -p 'ANSWER>' answer; printf 'VALUE:%s\\n' \"$answer\"\n")
            await _read_until(session, "ANSWER>")
            session.write("hello terminal\n")
            assert "VALUE:hello terminal" in await _read_until(
                session, "VALUE:hello terminal"
            )

            session.write("sleep 30\n")
            await asyncio.sleep(0.15)
            session.write("\x03")
            session.write("printf 'INTERRUPT_OK\\n'\n")
            assert "INTERRUPT_OK" in await _read_until(session, "INTERRUPT_OK")
        finally:
            await session.close()
        assert pid is not None
        try:
            os.kill(pid, signal.SIGCONT)
        except ProcessLookupError:
            pass
        else:
            raise AssertionError("terminal shell survived session cleanup")

    asyncio.run(scenario())


def test_web_terminal_injects_sdk_and_current_witd_endpoint():
    async def scenario() -> None:
        registry = TerminalRegistry()
        session = registry.create(witd_endpoint="127.0.0.1:9999")
        try:
            assert session.extra_environment["WITD_ENDPOINT"] == "127.0.0.1:9999"
            assert str(REPOSITORY_ROOT / "WIT_sdk") in session.extra_environment["PYTHONPATH"]
            assert "WIT_ACCESSORY_CONFIG" not in session.extra_environment
            assert str(REPOSITORY_ROOT / "WIT_core") in session.extra_environment["PYTHONPATH"]
        finally:
            await registry.discard(session)

    asyncio.run(scenario())
