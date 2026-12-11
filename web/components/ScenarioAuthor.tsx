'use client';

/**
 * Scenario authoring on the Cesium globe (issue #120).
 *
 * An interactive authoring surface: the user clicks the globe to place the
 * LAUNCH SITE (which becomes the geodetic origin), one THREAT, and optionally a
 * SENSOR with a translucent coverage dome. Inline number fields edit launch
 * speed/elevation/azimuth, threat speed/heading/climb, threat maneuver, and
 * sensor range. "Generate" turns the placement into a runnable SimConfig (via
 * lib/scenarioAuthor — the exact inverse of the globe's ENU->geodetic
 * projection), which can be run immediately (handed to the simulator surface) or
 * copied as JSON.
 *
 * Tokenless like CesiumGlobe: OpenStreetMap imagery, plain WGS-84 ellipsoid, no
 * ion token. This module is heavy (~Cesium) and is mounted ONLY via the lazy
 * `dynamic(ssr:false)` import on the active "Author" surface (app/page.tsx), so
 * the Cesium bundle never lands in the first-load JS or under any other tab.
 *
 * The Cesium runtime + globe playback (CesiumGlobe.tsx) are left untouched; this
 * is an additive authoring mode that shares the same dynamic-import strategy.
 */

import { useCallback, useEffect, useRef, useState } from 'react';
import 'cesium/Build/Cesium/Widgets/widgets.css';
import type { EntityConfig, EntitySimConfig, LegacySimConfig, SimConfig, ScenarioPreset } from '@/lib/types';
import { loadPresetManifest, loadPresetConfig } from '@/lib/presets';
import { enuToLatLonAlt } from '@/lib/enuToGeodetic';
import {
  buildAuthoredConfig,
  authoredFromConfig,
  geodeticToEnu,
  buildMixedDomainPreset,
  importScenarioJson,
  exportScenarioJson,
  ENTITY_MODEL_OPTIONS,
  FIXED_WING_ARCHETYPES,
  createDefaultEntity,
  type DomainArchetype,
  type AuthoredScenario,
  type GeodeticPoint,
} from '@/lib/scenarioAuthor';

function ensureCesiumBaseUrl() {
  if (typeof window === 'undefined') return;
  const w = window as unknown as { CESIUM_BASE_URL?: string };
  if (!w.CESIUM_BASE_URL) w.CESIUM_BASE_URL = '/cesium';
}

export interface ScenarioAuthorProps {
  /** Hand the authored SimConfig to the simulator surface and run it. */
  onRun: (config: SimConfig) => void;
  running: boolean;
}

type PlaceMode = 'launch' | 'threat' | 'sensor' | 'entity';

const THREAT_MANEUVERS = ['constant', 'weave', 'barrel', 'jink'];

/** Default scenario when authoring from scratch (no preset). */
const DEFAULT_SCENARIO: AuthoredScenario = {
  launch: { lat_deg: 28.4889, lon_deg: -80.5778, alt_m: 0 },
  threat: { lat_deg: 28.52, lon_deg: -80.49, alt_m: 3500 },
  sensor: undefined,
  sensorRange_m: 15000,
  launch_speed_m_s: 900,
  launch_elevation_deg: 42,
  launch_azimuth_deg: 0,
  threat_speed_m_s: 280,
  threat_heading_deg: 225,
  threat_climb_m_s: -40,
  threat_maneuver: 'constant',
};

export default function ScenarioAuthor({ onRun, running }: ScenarioAuthorProps) {
  const containerRef = useRef<HTMLDivElement | null>(null);
  type CesiumModule = typeof import('cesium');
  type CesiumViewer = InstanceType<CesiumModule['Viewer']>;
  type CesiumEventHandler = InstanceType<CesiumModule['ScreenSpaceEventHandler']>;
  const viewerRef = useRef<CesiumViewer | null>(null);
  // The screen-space click handler, destroyed alongside the viewer.
  const handlerRef = useRef<CesiumEventHandler | null>(null);
  // Cesium module + helpers captured after dynamic import, used by handlers.
  const cesiumRef = useRef<CesiumModule | null>(null);
  const redrawRef = useRef<(() => void) | null>(null);

  const [ready, setReady] = useState(false);
  const [placeMode, setPlaceMode] = useState<PlaceMode>('launch');
  const [scenario, setScenario] = useState<AuthoredScenario>(DEFAULT_SCENARIO);
  // Preset base whose non-authored blocks pass through into the generated config.
  const [presets, setPresets] = useState<ScenarioPreset[]>([]);
  const [presetFile, setPresetFile] = useState('');
  const [baseConfig, setBaseConfig] = useState<LegacySimConfig | null>(null);
  const [mixedConfig, setMixedConfig] = useState<EntitySimConfig | null>(null);
  const [selectedEntityId, setSelectedEntityId] = useState('');
  const [json, setJson] = useState<string>('');
  const [validationError, setValidationError] = useState<string>('');
  const [copied, setCopied] = useState(false);

  // Keep a ref to the latest scenario so Cesium click handlers (registered once)
  // always see current state without re-binding listeners.
  const scenarioRef = useRef(scenario);
  scenarioRef.current = scenario;
  const placeModeRef = useRef(placeMode);
  placeModeRef.current = placeMode;
  const mixedConfigRef = useRef(mixedConfig);
  mixedConfigRef.current = mixedConfig;
  const selectedEntityIdRef = useRef(selectedEntityId);
  selectedEntityIdRef.current = selectedEntityId;

  // Load presets for the "start from a preset" round-trip.
  useEffect(() => {
    let alive = true;
    loadPresetManifest()
      .then((list) => {
        if (alive) setPresets(list);
      })
      .catch(() => {
        /* offline/mock: no presets, author from scratch */
      });
    return () => {
      alive = false;
    };
  }, []);

  /** Redraw all authored entities from the current scenario. */
  const redraw = useCallback(() => {
    const Cesium = cesiumRef.current;
    const v = viewerRef.current;
    if (!Cesium || !v) return;
    const { Cartesian3, Color } = Cesium;
    v.entities.removeAll();
    const mixed = mixedConfigRef.current;
    if (mixed?.schema_version === 2 && mixed.entities) {
      const origin = mixed.origin;
      mixed.entities.forEach((entity) => {
        const [east, north, up] = entity.initial.position_m;
        const point = enuToLatLonAlt(
          east, north, up,
          origin.lat0_deg, origin.lon0_deg, origin.alt0_m,
        );
        v.entities.add({
          name: entity.entity_id,
          position: Cartesian3.fromDegrees(point.lon_deg, point.lat_deg, point.alt_m),
          point: {
            pixelSize: selectedEntityIdRef.current === entity.entity_id ? 15 : 11,
            color: Color.fromCssColorString(
              selectedEntityIdRef.current === entity.entity_id ? '#f6ad55' : '#4fd1c5',
            ),
            outlineColor: Color.BLACK,
            outlineWidth: 2,
          },
          label: {
            text: entity.entity_id,
            font: '12px sans-serif',
            fillColor: Color.WHITE,
            showBackground: true,
            backgroundColor: Color.fromCssColorString('#0f141bcc'),
            pixelOffset: new Cartesian3(0, -22, 0),
          },
        });
      });
      return;
    }
    const s = scenarioRef.current;

    // Launch site (origin).
    v.entities.add({
      name: 'Launch site (origin)',
      position: Cartesian3.fromDegrees(
        s.launch.lon_deg,
        s.launch.lat_deg,
        s.launch.alt_m,
      ),
      point: {
        pixelSize: 13,
        color: Color.fromCssColorString('#4fd1c5'),
        outlineColor: Color.BLACK,
        outlineWidth: 2,
      },
      label: {
        text: 'Launch',
        font: '12px sans-serif',
        fillColor: Color.WHITE,
        showBackground: true,
        backgroundColor: Color.fromCssColorString('#0f141bcc'),
        pixelOffset: new Cartesian3(0, -22, 0),
      },
    });

    // Threat.
    v.entities.add({
      name: 'Threat',
      position: Cartesian3.fromDegrees(
        s.threat.lon_deg,
        s.threat.lat_deg,
        s.threat.alt_m,
      ),
      point: {
        pixelSize: 13,
        color: Color.fromCssColorString('#f6ad55'),
        outlineColor: Color.BLACK,
        outlineWidth: 2,
      },
      label: {
        text: 'Threat',
        font: '12px sans-serif',
        fillColor: Color.WHITE,
        showBackground: true,
        backgroundColor: Color.fromCssColorString('#0f141bcc'),
        pixelOffset: new Cartesian3(0, -22, 0),
      },
    });

    // Optional sensor + translucent coverage dome.
    if (s.sensor) {
      const range = Math.max(100, s.sensorRange_m ?? 15000);
      v.entities.add({
        name: 'Sensor',
        position: Cartesian3.fromDegrees(
          s.sensor.lon_deg,
          s.sensor.lat_deg,
          s.sensor.alt_m,
        ),
        point: {
          pixelSize: 12,
          color: Color.fromCssColorString('#a78bfa'),
          outlineColor: Color.BLACK,
          outlineWidth: 2,
        },
        label: {
          text: 'Sensor',
          font: '12px sans-serif',
          fillColor: Color.WHITE,
          showBackground: true,
          backgroundColor: Color.fromCssColorString('#0f141bcc'),
          pixelOffset: new Cartesian3(0, -22, 0),
        },
        // Translucent hemispherical coverage volume (dome).
        ellipsoid: {
          radii: new Cartesian3(range, range, range),
          maximumCone: Math.PI / 2, // upper hemisphere
          material: Color.fromCssColorString('#a78bfa').withAlpha(0.18),
          outline: true,
          outlineColor: Color.fromCssColorString('#a78bfa').withAlpha(0.5),
        },
      });
    }
  }, []);
  redrawRef.current = redraw;

  // Mount the Cesium viewer once.
  useEffect(() => {
    let cancelled = false;
    ensureCesiumBaseUrl();

    import('cesium')
      .then((Cesium) => {
        if (cancelled || !containerRef.current) return;
        cesiumRef.current = Cesium;
        const {
          Viewer,
          OpenStreetMapImageryProvider,
          ImageryLayer,
          Ellipsoid,
          ScreenSpaceEventHandler,
          ScreenSpaceEventType,
        } = Cesium;

        const osm = ImageryLayer.fromProviderAsync(
          Promise.resolve(
            new OpenStreetMapImageryProvider({
              url: 'https://tile.openstreetmap.org/',
            }),
          ),
          {},
        );

        const viewer = new Viewer(containerRef.current, {
          baseLayer: osm,
          baseLayerPicker: false,
          geocoder: false,
          terrainProvider: undefined,
          ellipsoid: Ellipsoid.WGS84,
          animation: false,
          timeline: false,
          fullscreenButton: false,
          homeButton: false,
          sceneModePicker: true,
          navigationHelpButton: false,
          infoBox: false,
          selectionIndicator: false,
        });
        viewerRef.current = viewer;
        viewer.scene.globe.enableLighting = false;

        // Click-to-place: convert the picked screen point to geodetic and write
        // it into the active slot (launch / threat / sensor).
        const handler = new ScreenSpaceEventHandler(viewer.scene.canvas);
        handlerRef.current = handler;
        handler.setInputAction(
          (movement: { position: InstanceType<CesiumModule['Cartesian2']> }) => {
            const cartesian = viewer.scene.pickPosition
              ? viewer.scene.pickPosition(movement.position)
              : undefined;
            const ray = viewer.camera.getPickRay(movement.position);
            const globePt =
              cartesian ??
              (ray ? viewer.scene.globe.pick(ray, viewer.scene) : undefined);
            if (!globePt) return;
            const carto =
              Cesium.Cartographic.fromCartesian(globePt);
            const lat_deg = Cesium.Math.toDegrees(carto.latitude);
            const lon_deg = Cesium.Math.toDegrees(carto.longitude);
            const mode = placeModeRef.current;
            const mixed = mixedConfigRef.current;
            if (mode === 'entity' && mixed?.schema_version === 2 && mixed.origin) {
              const position = geodeticToEnu(
                { lat_deg, lon_deg, alt_m: 0 },
                mixed.origin,
              );
              const entityId = selectedEntityIdRef.current;
              setMixedConfig((previous) => previous ? {
                ...previous,
                entities: previous.entities?.map((entity) =>
                  entity.entity_id === entityId
                    ? {
                        ...entity,
                        initial: {
                          ...entity.initial,
                          position_m: [position[0], position[1], entity.initial.position_m[2]],
                        },
                      }
                    : entity,
                ),
              } : previous);
              setJson('');
              return;
            }
            setJson('');
            setValidationError('');
            setScenario((prev) => {
              if (mode === 'launch') {
                return {
                  ...prev,
                  launch: { lat_deg, lon_deg, alt_m: prev.launch.alt_m },
                };
              }
              if (mode === 'threat') {
                return {
                  ...prev,
                  threat: { lat_deg, lon_deg, alt_m: prev.threat.alt_m },
                };
              }
              return {
                ...prev,
                sensor: {
                  lat_deg,
                  lon_deg,
                  alt_m: prev.sensor?.alt_m ?? 0,
                },
              };
            });
          },
          ScreenSpaceEventType.LEFT_CLICK,
        );

        // Initial frame + draw.
        redrawRef.current?.();
        viewer.camera.flyTo({
          destination: Cesium.Cartesian3.fromDegrees(
            DEFAULT_SCENARIO.launch.lon_deg,
            DEFAULT_SCENARIO.launch.lat_deg,
            120000,
          ),
          duration: 0,
        });
        setReady(true);
      })
      .catch((err) => {
        console.error('[ScenarioAuthor] failed to initialize:', err);
      });

    return () => {
      cancelled = true;
      const h = handlerRef.current;
      if (h && !h.isDestroyed()) h.destroy();
      handlerRef.current = null;
      const v = viewerRef.current;
      if (v && !v.isDestroyed()) v.destroy();
      viewerRef.current = null;
      cesiumRef.current = null;
    };
  }, []);

  // Redraw whenever the scenario changes (and the viewer exists).
  useEffect(() => {
    if (ready) redrawRef.current?.();
  }, [scenario, mixedConfig, selectedEntityId, ready]);

  // ---- Inline numeric editing ------------------------------------------------
  function setNum(key: keyof AuthoredScenario, raw: string) {
    const val = Number(raw);
    if (!Number.isFinite(val)) return;
    setScenario((prev) => ({ ...prev, [key]: val }));
    setJson('');
    setValidationError('');
  }
  function setPointAlt(which: 'launch' | 'threat' | 'sensor', raw: string) {
    const val = Number(raw);
    if (!Number.isFinite(val)) return;
    setScenario((prev) => {
      const pt = prev[which] as GeodeticPoint | undefined;
      if (!pt) return prev;
      return { ...prev, [which]: { ...pt, alt_m: val } };
    });
    setJson('');
    setValidationError('');
  }

  // ---- Preset round-trip -----------------------------------------------------
  async function onPresetChange(file: string) {
    setPresetFile(file);
    if (!file) {
      setBaseConfig(null);
      setMixedConfig(null);
      setValidationError('');
      setScenario(DEFAULT_SCENARIO);
      setSelectedEntityId('');
      setPlaceMode('launch');
      return;
    }
    try {
      const cfg = await loadPresetConfig(file);
      setValidationError('');
      if (cfg.schema_version === 2) {
        setMixedConfig(cfg);
        setSelectedEntityId(cfg.entities?.[0]?.entity_id ?? '');
        setPlaceMode('entity');
        setBaseConfig(null);
        setJson(JSON.stringify(cfg, null, 2));
        if (cesiumRef.current && viewerRef.current) {
          viewerRef.current.camera.flyTo({
            destination: cesiumRef.current.Cartesian3.fromDegrees(
              cfg.origin.lon0_deg, cfg.origin.lat0_deg, 120000,
            ),
            duration: 0.6,
          });
        }
        return;
      }
      setMixedConfig(null);
      setSelectedEntityId('');
      setPlaceMode('threat');
      setBaseConfig(cfg);
      const authored = authoredFromConfig(cfg);
      // Re-project the preset's ENU target.pos0 to a geodetic threat point so it
      // lands correctly on the globe; the launch point is the preset origin.
      const pos0 = cfg.target?.pos0 ?? [0, 0, 0];
      const g = enuToLatLonAlt(
        pos0[0],
        pos0[1],
        pos0[2],
        cfg.origin.lat0_deg,
        cfg.origin.lon0_deg,
        cfg.origin.alt0_m,
      );
      authored.threat = {
        lat_deg: g.lat_deg,
        lon_deg: g.lon_deg,
        alt_m: g.alt_m,
      };
      setScenario(authored);
      // Frame the new launch site.
      const Cesium = cesiumRef.current;
      const viewer = viewerRef.current;
      if (Cesium && viewer) {
        viewer.camera.flyTo({
          destination: Cesium.Cartesian3.fromDegrees(
            cfg.origin.lon0_deg,
            cfg.origin.lat0_deg,
            120000,
          ),
          duration: 0.6,
        });
      }
    } catch {
      /* leave as-is if the preset config can't be loaded */
    }
  }

  // ---- Generate / run / export ----------------------------------------------
  function generate(): SimConfig {
    return mixedConfig ?? buildAuthoredConfig(scenario, baseConfig);
  }
  function handleGenerate() {
    try {
      const text = exportScenarioJson(generate());
      setJson(text);
      setValidationError('');
      setCopied(false);
    } catch (e) {
      setValidationError(e instanceof Error ? e.message : String(e));
    }
  }
  function handleRun() {
    try {
      const config = generate();
      exportScenarioJson(config);
      setValidationError('');
      onRun(config);
    } catch (e) {
      setValidationError(e instanceof Error ? e.message : String(e));
    }
  }
  function handleImportedJson(text: string) {
    try {
      const imported = importScenarioJson(text);
      if (imported.schema_version === 2) {
        setMixedConfig(imported);
        setSelectedEntityId(imported.entities?.[0]?.entity_id ?? '');
        setPlaceMode('entity');
        setBaseConfig(null);
      } else {
        setMixedConfig(null);
        setBaseConfig(imported);
        setScenario(authoredFromConfig(imported));
        setPlaceMode('threat');
      }
      setJson(exportScenarioJson(imported));
      setValidationError('');
    } catch (e) {
      setValidationError(e instanceof Error ? e.message : String(e));
    }
  }
  async function handleCopy() {
    try {
      const text = exportScenarioJson(generate());
      setJson(text);
      await navigator.clipboard.writeText(text);
      setCopied(true);
      setTimeout(() => setCopied(false), 1500);
    } catch {
      /* clipboard blocked: the JSON is still visible in the textarea */
    }
  }
  function updateMixedConfig(updater: (config: EntitySimConfig) => EntitySimConfig) {
    setMixedConfig((previous) => previous ? updater(previous) : previous);
    setJson('');
    setValidationError('');
  }

  function updateEntity(entityId: string, updater: (entity: EntityConfig) => EntityConfig) {
    updateMixedConfig((config) => ({
      ...config,
      entities: config.entities.map((entity) =>
        entity.entity_id === entityId ? updater(entity) : entity,
      ),
    }));
  }

  function addEntity(domain: DomainArchetype) {
    const entity = createDefaultEntity(domain, (mixedConfig?.entities?.length ?? 0) + 1);
    let suffix = 1;
    const ids = new Set(mixedConfig?.entities?.map((item) => item.entity_id));
    while (ids.has(entity.entity_id)) {
      suffix += 1;
      entity.entity_id = `${domain}-${suffix}`;
    }
    updateMixedConfig((config) => ({ ...config, entities: [...(config.entities ?? []), entity] }));
    setSelectedEntityId(entity.entity_id);
  }

  function removeEntity(entityId: string) {
    updateMixedConfig((config) => ({
      ...config,
      entities: config.entities?.filter((entity) => entity.entity_id !== entityId),
    }));
    if (selectedEntityId === entityId) {
      setSelectedEntityId(mixedConfig?.entities?.find((entity) => entity.entity_id !== entityId)?.entity_id ?? '');
    }
  }

  function handleDownload() {
    try {
      const text = exportScenarioJson(generate());
      const blob = new Blob([text], { type: 'application/json' });
      const url = URL.createObjectURL(blob);
      const anchor = document.createElement('a');
      anchor.href = url;
      const config = generate();
      anchor.download = `${config.schema_version === 2 ? config.scenario_id : config.scenario}.json`;
      anchor.click();
      URL.revokeObjectURL(url);
      setJson(text);
      setValidationError('');
    } catch (error) {
      setValidationError(error instanceof Error ? error.message : String(error));
    }
  }

  function toggleSensor() {
    setJson('');
    setValidationError('');
    setScenario((prev) =>
      prev.sensor
        ? { ...prev, sensor: undefined }
        : {
            ...prev,
            sensor: {
              lat_deg: prev.launch.lat_deg + 0.05,
              lon_deg: prev.launch.lon_deg,
              alt_m: 0,
            },
          },
    );
  }

  // Live ENU readout of the threat about the current origin (for transparency).
  const enu = geodeticToEnu(scenario.threat, {
    lat0_deg: scenario.launch.lat_deg,
    lon0_deg: scenario.launch.lon_deg,
    alt0_m: scenario.launch.alt_m,
  });

  return (
    <div>
      <h3 style={{ margin: '0 0 4px' }}>
        Author scenario on the globe
      </h3>
      <p className="muted" style={{ marginTop: 0 }}>
        Pick a placement mode, then click the globe to set the launch site
        (origin), the threat, and an optional sensor. Generate a runnable
        SimConfig and launch it in the simulator. Tokenless OpenStreetMap imagery
        on the WGS-84 ellipsoid.
      </p>

      <div
        style={{
          display: 'flex',
          gap: 8,
          flexWrap: 'wrap',
          alignItems: 'center',
          marginBottom: 8,
        }}
      >
        {mixedConfig ? (
          <label className="field" style={{ margin: 0 }}>
            <span>Place entity on globe</span>
            <select
              value={selectedEntityId}
              onChange={(event) => {
                setSelectedEntityId(event.target.value);
                setPlaceMode('entity');
              }}
            >
              {(mixedConfig.entities ?? []).map((entity) => (
                <option key={entity.entity_id} value={entity.entity_id}>{entity.entity_id}</option>
              ))}
            </select>
          </label>
        ) : (
          <div className="seg" role="tablist" aria-label="Placement mode">
            {(['launch', 'threat', 'sensor'] as PlaceMode[]).map((mode) => (
              <button
                key={mode}
                type="button"
                role="tab"
                aria-selected={placeMode === mode}
                className={placeMode === mode ? 'segActive' : ''}
                onClick={() => setPlaceMode(mode)}
              >
                {`Place ${mode}`}
              </button>
            ))}
          </div>
        )}
        {presets.length > 0 ? (
          <label className="field" style={{ margin: 0 }}>
            <span>Start from preset</span>
            <select
              value={presetFile}
              onChange={(e) => onPresetChange(e.target.value)}
              disabled={running}
            >
              <option value="">— from scratch —</option>
              {presets.map((p) => (
                <option key={p.id} value={p.file}>
                  {p.label}
                </option>
              ))}
            </select>
          </label>
        ) : null}
        {!mixedConfig ? (
          <button type="button" onClick={toggleSensor}>
            {scenario.sensor ? 'Remove sensor' : 'Add sensor'}
          </button>
        ) : null}
        <button
          type="button"
          onClick={() => {
            const preset = buildMixedDomainPreset();
            setMixedConfig(preset);
            setSelectedEntityId(preset.entities?.[0]?.entity_id ?? '');
            setPlaceMode('entity');
            setBaseConfig(null);
            setJson(exportScenarioJson(preset));
            setValidationError('');
          }}
          disabled={running}
        >
          Mixed aircraft / car / boat
        </button>
      </div>

      <div
        ref={containerRef}
        className="author-globe"
        style={{
          borderRadius: 8,
          overflow: 'hidden',
          border: '1px solid #1f2a36',
          background: '#0f141b',
        }}
      />

      {mixedConfig ? (
        <MixedScenarioEditor
          config={mixedConfig}
          selectedEntityId={selectedEntityId}
          onSelect={setSelectedEntityId}
          onConfigChange={updateMixedConfig}
          onEntityChange={updateEntity}
          onAdd={addEntity}
          onRemove={removeEntity}
          disabled={running}
        />
      ) : (
      <div
        style={{
          display: 'grid',
          gridTemplateColumns: 'repeat(auto-fit, minmax(220px, 1fr))',
          gap: 12,
          marginTop: 12,
        }}
      >
        <fieldset>
          <legend>Launch (origin)</legend>
          <Read label="lat" unit="deg" value={scenario.launch.lat_deg} />
          <Read label="lon" unit="deg" value={scenario.launch.lon_deg} />
          <Num
            label="alt"
            unit="m"
            value={scenario.launch.alt_m}
            onChange={(v) => setPointAlt('launch', v)}
          />
          <Num
            label="Launch speed"
            unit="m/s"
            value={scenario.launch_speed_m_s}
            onChange={(v) => setNum('launch_speed_m_s', v)}
          />
          <Num
            label="Elevation"
            unit="deg"
            value={scenario.launch_elevation_deg}
            onChange={(v) => setNum('launch_elevation_deg', v)}
          />
          <Num
            label="Azimuth"
            unit="deg"
            value={scenario.launch_azimuth_deg}
            onChange={(v) => setNum('launch_azimuth_deg', v)}
          />
        </fieldset>

        <fieldset>
          <legend>Threat</legend>
          <Read label="lat" unit="deg" value={scenario.threat.lat_deg} />
          <Read label="lon" unit="deg" value={scenario.threat.lon_deg} />
          <Num
            label="alt"
            unit="m"
            value={scenario.threat.alt_m}
            onChange={(v) => setPointAlt('threat', v)}
          />
          <Num
            label="Speed"
            unit="m/s"
            value={scenario.threat_speed_m_s}
            onChange={(v) => setNum('threat_speed_m_s', v)}
          />
          <Num
            label="Heading (CW from N)"
            unit="deg"
            value={scenario.threat_heading_deg}
            onChange={(v) => setNum('threat_heading_deg', v)}
          />
          <Num
            label="Climb rate"
            unit="m/s"
            value={scenario.threat_climb_m_s}
            onChange={(v) => setNum('threat_climb_m_s', v)}
          />
          <label className="field">
            <span>Maneuver</span>
            <select
              value={scenario.threat_maneuver}
              onChange={(e) => {
                setScenario((p) => ({ ...p, threat_maneuver: e.target.value }));
                setJson('');
                setValidationError('');
              }}
            >
              {THREAT_MANEUVERS.map((m) => (
                <option key={m} value={m}>
                  {m}
                </option>
              ))}
            </select>
          </label>
          <p className="muted" style={{ margin: '4px 0 0', fontSize: 12 }}>
            ENU pos0 about origin: [{enu[0].toFixed(0)}, {enu[1].toFixed(0)},{' '}
            {enu[2].toFixed(0)}] m
          </p>
        </fieldset>

        {scenario.sensor ? (
          <fieldset>
            <legend>Sensor (coverage dome)</legend>
            <Read label="lat" unit="deg" value={scenario.sensor.lat_deg} />
            <Read label="lon" unit="deg" value={scenario.sensor.lon_deg} />
            <Num
              label="alt"
              unit="m"
              value={scenario.sensor.alt_m}
              onChange={(v) => setPointAlt('sensor', v)}
            />
            <Num
              label="Coverage range"
              unit="m"
              value={scenario.sensorRange_m ?? 15000}
              onChange={(v) => setNum('sensorRange_m', v)}
            />
            <p className="muted" style={{ margin: '4px 0 0', fontSize: 12 }}>
              Visual coverage volume only — not yet a core sensor block.
            </p>
          </fieldset>
        ) : null}
      </div>
      )}

      {validationError ? (
        <div role="alert" style={{ border: '1px solid var(--err)', color: 'var(--err)', borderRadius: 8, padding: 10, marginTop: 10 }}>
          <strong>Invalid scenario:</strong> {validationError}
        </div>
      ) : null}

      <div className="actions" style={{ marginTop: 12 }}>
        <button
          type="button"
          className="primary"
          onClick={handleRun}
          disabled={running}
        >
          {running ? 'Running…' : 'Run this scenario'}
        </button>
        <button type="button" onClick={handleGenerate} disabled={running}>
          Generate SimConfig JSON
        </button>
        <button type="button" onClick={handleCopy} disabled={running}>
          {copied ? 'Copied!' : 'Copy JSON'}
        </button>
        <button type="button" onClick={handleDownload} disabled={running}>
          Download JSON
        </button>
      </div>

      <label className="field" style={{ marginTop: 10 }}>
        <span>Import versioned scenario JSON</span>
        <input
          type="file"
          accept="application/json,.json"
          onChange={async (e) => {
            const file = e.target.files?.[0];
            if (file) handleImportedJson(await file.text());
          }}
          disabled={running}
        />
      </label>

      {json ? (
        <textarea
          readOnly
          value={json}
          spellCheck={false}
          style={{
            width: '100%',
            height: 220,
            marginTop: 10,
            fontFamily: 'monospace',
            fontSize: 12,
            background: '#0f141b',
            color: '#cbd5e0',
            border: '1px solid #1f2a36',
            borderRadius: 8,
            padding: 8,
          }}
        />
      ) : null}
    </div>
  );
}

interface MixedScenarioEditorProps {
  config: EntitySimConfig;
  selectedEntityId: string;
  onSelect: (entityId: string) => void;
  onConfigChange: (updater: (config: EntitySimConfig) => EntitySimConfig) => void;
  onEntityChange: (entityId: string, updater: (entity: EntityConfig) => EntityConfig) => void;
  onAdd: (domain: DomainArchetype) => void;
  onRemove: (entityId: string) => void;
  disabled: boolean;
}

function MixedScenarioEditor({
  config,
  selectedEntityId,
  onSelect,
  onConfigChange,
  onEntityChange,
  onAdd,
  onRemove,
  disabled,
}: MixedScenarioEditorProps) {
  const entities = config.entities ?? [];
  const selected = entities.find((entity) => entity.entity_id === selectedEntityId) ?? entities[0];

  function setConfigNumber(key: 'start_time_s' | 'end_time_s' | 'dt_s', raw: string) {
    const value = Number(raw);
    if (!Number.isFinite(value)) return;
    onConfigChange((previous) => ({ ...previous, [key]: value }));
  }

  function setOriginNumber(key: 'lat0_deg' | 'lon0_deg' | 'alt0_m', raw: string) {
    const value = Number(raw);
    if (!Number.isFinite(value)) return;
    onConfigChange((previous) => ({ ...previous, origin: { ...previous.origin, [key]: value } }));
  }

  function setVector(entity: EntityConfig, key: 'position_m' | 'velocity_mps', axis: number, raw: string) {
    const value = Number(raw);
    if (!Number.isFinite(value)) return;
    onEntityChange(entity.entity_id, (previous) => {
      const vector = [...previous.initial[key]] as [number, number, number];
      vector[axis] = value;
      return { ...previous, initial: { ...previous.initial, [key]: vector } };
    });
  }

  function setInitialNumber(entity: EntityConfig, key: keyof EntityConfig['initial'], raw: string) {
    const value = Number(raw);
    if (!Number.isFinite(value)) return;
    onEntityChange(entity.entity_id, (previous) => ({
      ...previous,
      initial: { ...previous.initial, [key]: value },
    }));
  }

  function changeDomain(entity: EntityConfig, domain: DomainArchetype) {
    const replacement = createDefaultEntity(domain);
    onEntityChange(entity.entity_id, () => ({
      ...replacement,
      entity_id: entity.entity_id,
      initial: {
        ...replacement.initial,
        position_m: entity.initial.position_m,
        velocity_mps: entity.initial.velocity_mps,
      },
    }));
  }

  const domain = (entity: EntityConfig): DomainArchetype =>
    entity.kind === 'aircraft' ? 'fixed_wing' : entity.kind === 'ground_vehicle' ? 'ground_vehicle' : 'surface_vessel';

  return (
    <section style={{ marginTop: 12 }}>
      <div className="row" style={{ flexWrap: 'wrap', gap: 8, alignItems: 'end' }}>
        <label className="field">
          <span>Scenario ID</span>
          <input
            value={config.scenario_id ?? ''}
            disabled={disabled}
            onChange={(event) => onConfigChange((previous) => ({ ...previous, scenario_id: event.target.value }))}
          />
        </label>
        <label className="field">
          <span>Seed</span>
          <input
            type="text"
            inputMode="numeric"
            value={String(config.seed)}
            onChange={(event) =>
              onConfigChange((previous) => ({ ...previous, seed: event.target.value }))
            }
          />
        </label>
        <Num label="Start" unit="s" value={config.start_time_s ?? 0} onChange={(raw) => setConfigNumber('start_time_s', raw)} />
        <Num label="End" unit="s" value={config.end_time_s ?? 0} onChange={(raw) => setConfigNumber('end_time_s', raw)} />
        <Num label="Step" unit="s" value={config.dt_s ?? 0} onChange={(raw) => setConfigNumber('dt_s', raw)} />
      </div>
      <p className="muted">Shared frame: <strong>ENU / WGS-84</strong>. Shared settings apply to every entity.</p>
      <div className="row" style={{ flexWrap: 'wrap', gap: 8 }}>
        <Num label="Origin latitude" unit="deg" value={config.origin.lat0_deg} onChange={(raw) => setOriginNumber('lat0_deg', raw)} />
        <Num label="Origin longitude" unit="deg" value={config.origin.lon0_deg} onChange={(raw) => setOriginNumber('lon0_deg', raw)} />
        <Num label="Origin altitude" unit="m" value={config.origin.alt0_m} onChange={(raw) => setOriginNumber('alt0_m', raw)} />
      </div>

      <div className="actions" style={{ marginTop: 10 }}>
        <button type="button" disabled={disabled} onClick={() => onAdd('fixed_wing')}>Add aircraft</button>
        <button type="button" disabled={disabled} onClick={() => onAdd('ground_vehicle')}>Add car</button>
        <button type="button" disabled={disabled} onClick={() => onAdd('surface_vessel')}>Add boat</button>
        <span className="muted">Rotorcraft and spacecraft are unavailable in this fast-tier web mode.</span>
      </div>

      {entities.length ? (
        <div style={{ display: 'grid', gridTemplateColumns: 'minmax(180px, 0.65fr) minmax(260px, 1.35fr)', gap: 12, marginTop: 12 }} className="entity-editor">
          <div className="panel" style={{ margin: 0, padding: 10 }}>
            <strong>Entities</strong>
            {entities.map((entity) => (
              <button
                key={entity.entity_id}
                type="button"
                className={selected?.entity_id === entity.entity_id ? 'segActive' : ''}
                style={{ display: 'block', width: '100%', textAlign: 'left', marginTop: 6 }}
                onClick={() => onSelect(entity.entity_id)}
              >
                {entity.entity_id || '(missing ID)'} · {ENTITY_MODEL_OPTIONS[domain(entity)].label}
              </button>
            ))}
          </div>
          {selected ? (
            <fieldset style={{ margin: 0 }}>
              <legend>Edit {selected.entity_id}</legend>
              <div className="row" style={{ flexWrap: 'wrap', gap: 8 }}>
                <label className="field">
                  <span>Stable entity ID</span>
                  <input
                    value={selected.entity_id}
                    disabled={disabled}
                    onChange={(event) => {
                      const oldId = selected.entity_id;
                      onEntityChange(oldId, (entity) => ({ ...entity, entity_id: event.target.value }));
                      onSelect(event.target.value);
                    }}
                  />
                </label>
                <label className="field">
                  <span>Generic archetype</span>
                  <select value={domain(selected)} disabled={disabled} onChange={(event) => changeDomain(selected, event.target.value as DomainArchetype)}>
                    {(Object.entries(ENTITY_MODEL_OPTIONS) as [DomainArchetype, (typeof ENTITY_MODEL_OPTIONS)[DomainArchetype]][]).map(([key, option]) => (
                      <option key={key} value={key}>{option.label}</option>
                    ))}
                  </select>
                </label>
                <label className="field">
                  <span>Fast-tier model</span>
                  <input readOnly value={selected.model} title="Fast-tier registry model; unavailable models are never substituted." />
                </label>
              </div>
              <div className="row" style={{ flexWrap: 'wrap', gap: 8 }}>
                {(['position_m', 'velocity_mps'] as const).map((key) => (
                  <fieldset key={key} style={{ flex: '1 1 260px', marginTop: 8 }}>
                    <legend>{key}</legend>
                    {['east', 'north', 'up'].map((axisLabel, axis) => (
                      <Num key={axisLabel} label={axisLabel} unit={key === 'position_m' ? 'm' : 'm/s'} value={selected.initial[key][axis]} onChange={(raw) => setVector(selected, key, axis, raw)} />
                    ))}
                  </fieldset>
                ))}
              </div>
              {selected.kind === 'aircraft' ? (
                <div className="row" style={{ flexWrap: 'wrap', gap: 8 }}>
                  <label className="field"><span>Fixed-wing archetype</span>
                    <select value={selected.initial.archetype} disabled={disabled} onChange={(event) => onEntityChange(selected.entity_id, (entity) => ({ ...entity, initial: { ...entity.initial, archetype: event.target.value } }))}>
                      {FIXED_WING_ARCHETYPES.map((value) => <option key={value} value={value}>{value}</option>)}
                    </select>
                  </label>
                  <Num label="Desired speed" unit="m/s" value={selected.initial.desired_speed_mps ?? 0} onChange={(raw) => setInitialNumber(selected, 'desired_speed_mps', raw)} />
                  <Num label="Desired heading" unit="rad" value={selected.initial.desired_heading_rad ?? 0} onChange={(raw) => setInitialNumber(selected, 'desired_heading_rad', raw)} />
                  <Num label="Desired flight angle" unit="rad" value={selected.initial.desired_fpa_rad ?? 0} onChange={(raw) => setInitialNumber(selected, 'desired_fpa_rad', raw)} />
                </div>
              ) : null}
              {selected.kind === 'ground_vehicle' ? (
                <div className="row" style={{ flexWrap: 'wrap', gap: 8 }}>
                  <Num label="Wheelbase" unit="m" value={selected.initial.wheelbase_m ?? 0} onChange={(raw) => setInitialNumber(selected, 'wheelbase_m', raw)} />
                  <Num label="Max steering" unit="rad" value={selected.initial.max_steering_rad ?? 0} onChange={(raw) => setInitialNumber(selected, 'max_steering_rad', raw)} />
                  <Num label="Max speed" unit="m/s" value={selected.initial.max_speed_mps ?? 0} onChange={(raw) => setInitialNumber(selected, 'max_speed_mps', raw)} />
                  <Num label="Max acceleration" unit="m/s²" value={selected.initial.max_accel_mps2 ?? 0} onChange={(raw) => setInitialNumber(selected, 'max_accel_mps2', raw)} />
                </div>
              ) : null}
              {selected.kind === 'surface_vessel' ? (
                <div className="row" style={{ flexWrap: 'wrap', gap: 8 }}>
                  <Num label="Desired speed" unit="m/s" value={selected.initial.desired_speed_mps ?? 0} onChange={(raw) => setInitialNumber(selected, 'desired_speed_mps', raw)} />
                  <Num label="Desired heading" unit="rad" value={selected.initial.desired_heading_rad ?? 0} onChange={(raw) => setInitialNumber(selected, 'desired_heading_rad', raw)} />
                  <Num label="Max speed" unit="m/s" value={selected.initial.max_speed_mps ?? 0} onChange={(raw) => setInitialNumber(selected, 'max_speed_mps', raw)} />
                  <Num label="Max turn rate" unit="rad/s" value={selected.initial.max_turn_radps ?? 0} onChange={(raw) => setInitialNumber(selected, 'max_turn_radps', raw)} />
                </div>
              ) : null}
              <button type="button" disabled={disabled} onClick={() => onRemove(selected.entity_id)}>Remove entity</button>
            </fieldset>
          ) : null}
        </div>
      ) : <p className="muted">Add at least one entity before running.</p>}
    </section>
  );
}

// --- Small inline-field helpers (kept local to avoid touching shared styles) --

function Num({
  label,
  unit,
  value,
  onChange,
}: {
  label: string;
  unit?: string;
  value: number;
  onChange: (raw: string) => void;
}) {
  return (
    <label className="field">
      <span>
        {label}
        {unit ? <em className="unit"> {unit}</em> : null}
      </span>
      <input
        type="number"
        step="any"
        value={Number.isFinite(value) ? value : ''}
        onChange={(e) => onChange(e.target.value)}
      />
    </label>
  );
}

function Read({
  label,
  unit,
  value,
}: {
  label: string;
  unit?: string;
  value: number;
}) {
  return (
    <label className="field">
      <span>
        {label}
        {unit ? <em className="unit"> {unit}</em> : null}
      </span>
      <input type="text" readOnly value={value.toFixed(5)} />
    </label>
  );
}
