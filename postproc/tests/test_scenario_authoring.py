import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def test_mixed_entity_web_preset_matches_canonical_contract():
    manifest = json.loads((ROOT / "web/public/scenarios/index.json").read_text())
    entry = next(p for p in manifest["presets"] if p["id"] == "mixed_domain")
    assert entry["schema_version"] == 2
    assert entry["surface"] == "author"

    public = json.loads((ROOT / "web/public/scenarios" / entry["file"]).read_text())
    canonical = json.loads((ROOT / "configs/mixed_domain.json").read_text())

    assert public == canonical
    assert public["schema_version"] == 2
    assert public["frame"] == "enu-wgs84"
    assert {entity["kind"] for entity in public["entities"]} == {
        "aircraft",
        "ground_vehicle",
        "surface_vessel",
    }
    assert [entity["entity_id"] for entity in public["entities"]] == [
        "aircraft-1",
        "ground-1",
        "vessel-1",
    ]


def test_mixed_entity_web_preset_only_uses_fast_tier_models():
    tiers = json.loads((ROOT / "configs/tiers.json").read_text())
    scenario = json.loads((ROOT / "configs/mixed_domain.json").read_text())

    fast_models = {model for model, tier in tiers["models"]["Entity"].items() if tier == "fast"}
    assert {entity["model"] for entity in scenario["entities"]} <= fast_models


def test_mock_entity_fixture_is_representative():
    fixture = json.loads((ROOT / "web/public/sample_entity_result.json").read_text())
    assert fixture["schema_version"] == 2
    assert {entity["kind"] for entity in fixture["entities"]} == {
        "aircraft",
        "ground_vehicle",
        "surface_vessel",
    }
    assert "timestamps_s" in fixture
    assert "series" not in fixture


def test_schema_v2_presets_are_excluded_from_legacy_consumers():
    param_form = (ROOT / "web/components/ParamForm.tsx").read_text()
    compare_panel = (ROOT / "web/components/ComparePanel.tsx").read_text()
    for source in (param_form, compare_panel):
        assert "preset.surface !== 'author'" in source
        assert "preset.schema_version !== 2" in source


def test_replay_controls_share_time_playback_and_visibility_with_globe():
    page = (ROOT / "web/app/page.tsx").read_text()
    controls = (ROOT / "web/components/ReplayControls.tsx").read_text()
    globe = (ROOT / "web/components/CesiumGlobe.tsx").read_text()
    assert "visibleIds={replayVisibleIds}" in page
    assert "playing={replayPlaying}" in page
    assert "onVisibleIdsChange" in controls
    assert "playbackRef.current?.setTime_s(time_s)" in globe
    assert "playbackRef.current?.setPlaying(playing)" in globe
    assert "playbackRef.current?.setVisibleIds(visibleIds)" in globe


def test_schema_v2_validation_allows_optional_initial_defaults():
    source = (ROOT / "web/lib/scenarioAuthor.ts").read_text()
    assert "requiredByKind" not in source
    assert "must be finite when provided" in source
    assert "if (kind === 'aircraft' && initial.archetype !== undefined" in source


def test_legacy_import_projects_target_position_like_preset_load():
    source = (ROOT / "web/lib/scenarioAuthor.ts").read_text()
    component = (ROOT / "web/components/ScenarioAuthor.tsx").read_text()
    assert "const threat = enuToLatLonAlt(" in source
    assert "cfg.target.pos0[0]" in source
    assert "setScenario(authoredFromConfig(imported))" in component


def test_types_discriminate_entity_schema_from_legacy_contract():
    types = (ROOT / "web/lib/types.ts").read_text()
    author = (ROOT / "web/lib/scenarioAuthor.ts").read_text()
    assert "export type SimConfig = LegacySimConfig | EntitySimConfig" in types
    assert "export type SimResult = LegacySimResult | EntitySimResult" in types
    assert "series: SimSeries" not in types[types.index("interface EntitySimResult") :]
    assert "} as SimConfig" not in author
