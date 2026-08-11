from pathlib import Path


REPOSITORY_ROOT = Path(".")


def test_disable_script_stops_and_disables_legacy_boot_service() -> None:
    script = (
        REPOSITORY_ROOT / "scripts" / "disable_xrce_agent_service.sh"
    ).read_text(encoding="utf-8")

    assert "systemctl disable --now racing-xrce-agent.service" in script
    assert "systemctl reset-failed racing-xrce-agent.service" in script
    assert "systemctl is-enabled --quiet racing-xrce-agent.service" in script
    assert "systemctl is-active --quiet racing-xrce-agent.service" in script
    assert "pkill -x MicroXRCEAgent" in script
