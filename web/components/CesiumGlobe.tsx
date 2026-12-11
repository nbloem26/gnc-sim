'use client';

/**
 * 3D Globe (issue #48 / #27): a CesiumJS globe that replays the engagement.
 *
 * It consumes the same `SimResult.series` as every other panel (LIVE-WASM or the
 * committed mock sample), projects the interceptor & threat ENU tracks to
 * geodetic lat/lon/altitude about the result origin, and drives time-dynamic
 * entities via `SampledPositionProperty` over the Cesium clock — so the built-in
 * animation/timeline widgets give play / pause / scrub for free.
 *
 * Tokenless by design: imagery comes from OpenStreetMap tiles (no Cesium ion
 * token), terrain is the plain WGS-84 ellipsoid, and Cesium's runtime assets are
 * served from `/cesium` (copied out of node_modules at build time — see
 * scripts/copy-cesium-assets.mjs). Nothing here requires `Cesium.Ion.defaultAccessToken`.
 *
 * This whole module is heavy (~Cesium). It is mounted ONLY via the lazy
 * `dynamic(ssr:false)` import on the active "3D Globe" tab (app/page.tsx), so the
 * Cesium bundle never lands in the first-load JS or under any other tab.
 */

import { useEffect, useRef } from 'react';
import 'cesium/Build/Cesium/Widgets/widgets.css';
import type { SimResult } from '@/lib/types';
import type { ReplayRun } from '@/lib/multiRun';
import { enuToLatLonAlt } from '@/lib/enuToGeodetic';
import { zoomTimelineIfPresent } from '@/lib/replayRuntime';

// Cesium needs to know where its Workers/Assets/Widgets/ThirdParty live before
// the module wires up its worker pool. Must be set before the Viewer is built.
function ensureCesiumBaseUrl() {
  if (typeof window === 'undefined') return;
  const w = window as unknown as { CESIUM_BASE_URL?: string };
  if (!w.CESIUM_BASE_URL) w.CESIUM_BASE_URL = '/cesium';
}

interface TrackStyle {
  /** Cesium CSS color name resolved via Color.fromCssColorString. */
  cssColor: string;
  label: string;
}

const VEH_STYLE: TrackStyle = { cssColor: '#4fd1c5', label: 'Interceptor' };
const TGT_STYLE: TrackStyle = { cssColor: '#f6ad55', label: 'Threat' };

/** Cap entity samples so very long runs stay responsive on the globe. */
function sampleStride(n: number, maxSamples = 1200): number {
  return n <= maxSamples ? 1 : Math.ceil(n / maxSamples);
}

interface CesiumGlobeProps {
  result: SimResult;
  time_s?: number;
  playing?: boolean;
  visibleIds?: Set<string>;
  overlays?: ReplayRun[];
  visibleOverlayIds?: Set<string>;
}

export default function CesiumGlobe({
  result,
  time_s,
  playing = false,
  visibleIds,
  overlays,
  visibleOverlayIds,
}: CesiumGlobeProps) {
  const containerRef = useRef<HTMLDivElement | null>(null);
  const playbackRef = useRef<{
    setTime_s: (nextTime_s: number) => void;
    setPlaying: (nextPlaying: boolean) => void;
    setVisibleIds: (ids: Set<string>) => void;
    setVisibleOverlayIds: (ids: Set<string>) => void;
  } | null>(null);
  const playbackStateRef = useRef({ time_s, playing, visibleIds, visibleOverlayIds });
  playbackStateRef.current = { time_s, playing, visibleIds, visibleOverlayIds };
  // Hold the live Viewer so the effect cleanup can destroy it on unmount.
  const viewerRef = useRef<{ destroy: () => void; isDestroyed: () => boolean } | null>(
    null,
  );

  useEffect(() => {
    let cancelled = false;
    ensureCesiumBaseUrl();

    // Dynamic import keeps Cesium out of the synchronous module graph; combined
    // with the lazy tab mount it lands only in this code-split chunk.
    import('cesium')
      .then((Cesium) => {
        if (cancelled || !containerRef.current) return;

        const {
          Viewer,
          OpenStreetMapImageryProvider,
          ImageryLayer,
          Ellipsoid,
          JulianDate,
          ClockRange,
          SampledPositionProperty,
          Cartesian3,
          Color,
          PolylineGlowMaterialProperty,
          PathGraphics,
          TimeIntervalCollection,
          TimeInterval,
          HeightReference,
        } = Cesium;

        const overlayRuns = overlays ?? [];
        const replayRuns: ReplayRun[] = overlayRuns.length ? overlayRuns : [{
          id: 'current',
          label: 'Current run',
          color: VEH_STYLE.cssColor,
          result,
          provenance: { source: 'current-run' },
        }];
        const timesFor = (runResult: SimResult) => runResult.schema_version === 2
          ? runResult.timestamps_s
          : runResult.series.t;
        const t0 = Math.min(...replayRuns.map((run) => timesFor(run.result)[0] ?? 0));
        const tEnd = Math.max(...replayRuns.map((run) => {
          const times_s = timesFor(run.result);
          return times_s.at(-1) ?? 0;
        }));

        const osm = ImageryLayer.fromProviderAsync(
          Promise.resolve(new OpenStreetMapImageryProvider({ url: 'https://tile.openstreetmap.org/' })),
          {},
        );
        const viewer = new Viewer(containerRef.current, {
          baseLayer: osm,
          baseLayerPicker: false,
          geocoder: false,
          terrainProvider: undefined,
          ellipsoid: Ellipsoid.WGS84,
          animation: playbackStateRef.current.time_s === undefined,
          timeline: playbackStateRef.current.time_s === undefined,
          fullscreenButton: false,
          homeButton: false,
          sceneModePicker: true,
          navigationHelpButton: false,
          infoBox: false,
          selectionIndicator: false,
        });
        viewerRef.current = viewer;
        viewer.scene.globe.enableLighting = false;

        const start = JulianDate.fromDate(new Date('2026-01-01T00:00:00Z'));
        const stop = JulianDate.addSeconds(start, tEnd - t0, new JulianDate());
        viewer.clock.startTime = start.clone();
        viewer.clock.stopTime = stop.clone();
        viewer.clock.currentTime = start.clone();
        viewer.clock.clockRange = ClockRange.LOOP_STOP;
        viewer.clock.multiplier = 1;
        zoomTimelineIfPresent(viewer, start, stop);

        const entityOverlayIds = new Map<string, string>();
        function buildTrack(
          positions: number[][],
          timestamps_s: number[],
          startIndex: number,
          origin: SimResult['origin'],
        ): InstanceType<typeof SampledPositionProperty> {
          const property = new SampledPositionProperty();
          const stride = sampleStride(positions.length);
          const addSample = (index: number) => {
            const timestampIndex = Math.min(timestamps_s.length - 1, startIndex + index);
            const when = JulianDate.addSeconds(start, timestamps_s[timestampIndex] - t0, new JulianDate());
            const position = positions[index];
            const geodetic = enuToLatLonAlt(
              position[0], position[1], position[2],
              origin.lat0_deg, origin.lon0_deg, origin.alt0_m,
            );
            property.addSample(when, Cartesian3.fromDegrees(geodetic.lon_deg, geodetic.lat_deg, geodetic.alt_m));
          };
          for (let index = 0; index < positions.length; index += stride) addSample(index);
          if ((positions.length - 1) % stride !== 0) addSample(positions.length - 1);
          return property;
        }

        function addEntity(
          id: string,
          overlayId: string,
          positions: number[][],
          timestamps_s: number[],
          startIndex: number,
          origin: SimResult['origin'],
          style: TrackStyle,
        ) {
          const color = Color.fromCssColorString(style.cssColor);
          const first_s = timestamps_s[startIndex] ?? timestamps_s[0] ?? 0;
          const last_s = timestamps_s[Math.min(timestamps_s.length - 1, startIndex + positions.length - 1)] ?? tEnd;
          const availability = new TimeIntervalCollection([new TimeInterval({
            start: JulianDate.addSeconds(start, first_s - t0, new JulianDate()),
            stop: JulianDate.addSeconds(start, last_s - t0, new JulianDate()),
          })]);
          entityOverlayIds.set(id, overlayId);
          viewer.entities.add({
            id,
            name: style.label,
            availability,
            position: buildTrack(positions, timestamps_s, startIndex, origin),
            point: { pixelSize: 10, color, outlineColor: Color.BLACK, outlineWidth: 1, heightReference: HeightReference.NONE },
            path: new PathGraphics({
              resolution: 1,
              width: 3,
              leadTime: 0,
              trailTime: last_s - first_s,
              material: new PolylineGlowMaterialProperty({ glowPower: 0.2, color }),
            }),
          });
        }

        for (const run of replayRuns) {
          const runResult = run.result;
          const prefix = overlayRuns.length ? `${run.id}:` : '';
          if (runResult.schema_version === 2) {
            runResult.entities.forEach((entity, index) => addEntity(
              `${prefix}${entity.entity_id}`,
              run.id,
              entity.channels.position_m,
              runResult.timestamps_s,
              entity.start_index,
              runResult.origin,
              {
                cssColor: overlayRuns.length ? run.color : ['#4fd1c5', '#f6ad55', '#a78bfa', '#63b3ed', '#68d391'][index % 5],
                label: `${overlayRuns.length ? `${run.label} · ` : ''}${entity.entity_id} · ${entity.kind}`,
              },
            ));
          } else {
            const series = runResult.series;
            const n = Math.min(series.t.length, series.veh_x.length, series.tgt_x.length);
            const toPositions = (xs: number[], ys: number[], zs: number[]) =>
              xs.slice(0, n).map((x, index) => [x, ys[index], zs[index]]);
            addEntity(`${prefix}vehicle`, run.id, toPositions(series.veh_x, series.veh_y, series.veh_z), series.t, 0, runResult.origin,
              { cssColor: overlayRuns.length ? run.color : VEH_STYLE.cssColor, label: `${overlayRuns.length ? `${run.label} · ` : ''}Interceptor` });
            addEntity(`${prefix}target`, run.id, toPositions(series.tgt_x, series.tgt_y, series.tgt_z), series.t, 0, runResult.origin,
              { cssColor: overlayRuns.length ? run.color : TGT_STYLE.cssColor, label: `${overlayRuns.length ? `${run.label} · ` : ''}Threat` });
            if (!overlayRuns.length) {
              const last = n - 1;
              const impact = enuToLatLonAlt(series.veh_x[last], series.veh_y[last], series.veh_z[last], runResult.origin.lat0_deg, runResult.origin.lon0_deg, runResult.origin.alt0_m);
              viewer.entities.add({
                name: runResult.intercept ? 'Intercept' : 'Closest approach',
                position: Cartesian3.fromDegrees(impact.lon_deg, impact.lat_deg, impact.alt_m),
                point: { pixelSize: 12, color: Color.fromCssColorString('#fc8181'), outlineColor: Color.WHITE, outlineWidth: 2 },
              });
            }
          }
        }

        playbackRef.current = {
          setTime_s(nextTime_s: number) {
            viewer.clock.currentTime = JulianDate.addSeconds(
              start,
              Math.max(t0, Math.min(tEnd, nextTime_s)) - t0,
              new JulianDate(),
            );
          },
          setPlaying(nextPlaying: boolean) {
            viewer.clock.shouldAnimate = nextPlaying;
          },
          setVisibleIds(ids: Set<string>) {
            for (const entity of viewer.entities.values) {
              if (overlayRuns.length === 0 && typeof entity.id === 'string') entity.show = ids.has(entity.id);
            }
          },
          setVisibleOverlayIds(ids: Set<string>) {
            for (const entity of viewer.entities.values) {
              if (typeof entity.id === 'string') {
                const overlayId = entityOverlayIds.get(entity.id);
                if (overlayId) entity.show = ids.has(overlayId);
              }
            }
          },
        };
        // Frame the engagement and start playback at the shared controls state.
        viewer.zoomTo(viewer.entities).catch(() => {
          /* zoomTo rejects if cancelled by a quick unmount — ignore */
        });
        const currentPlayback = playbackStateRef.current;
        playbackRef.current.setTime_s(currentPlayback.time_s ?? t0);
        playbackRef.current.setPlaying(currentPlayback.playing);
        if (currentPlayback.visibleIds) playbackRef.current.setVisibleIds(currentPlayback.visibleIds);
        if (currentPlayback.visibleOverlayIds) {
          playbackRef.current.setVisibleOverlayIds(currentPlayback.visibleOverlayIds);
        }
      })
      .catch((err) => {
        // Surface load failures (e.g. assets not served) without crashing React.
        console.error('[CesiumGlobe] failed to initialize:', err);
      });

    return () => {
      cancelled = true;
      playbackRef.current = null;
      const v = viewerRef.current;
      if (v && !v.isDestroyed()) v.destroy();
      viewerRef.current = null;
    };
  }, [result, overlays]);

  useEffect(() => {
    if (time_s !== undefined) playbackRef.current?.setTime_s(time_s);
  }, [time_s]);

  useEffect(() => {
    playbackRef.current?.setPlaying(playing);
  }, [playing]);

  useEffect(() => {
    if (visibleIds) playbackRef.current?.setVisibleIds(visibleIds);
  }, [visibleIds]);

  useEffect(() => {
    if (visibleOverlayIds) playbackRef.current?.setVisibleOverlayIds(visibleOverlayIds);
  }, [visibleOverlayIds]);

  return (
    <div>
      <h3 style={{ margin: '0 0 4px' }}>
        3D Globe — {result.schema_version === 2 ? 'Entity Replay' : 'Engagement Playback'}
      </h3>
      <div
        ref={containerRef}
        style={{
          height: 520,
          borderRadius: 8,
          overflow: 'hidden',
          border: '1px solid #1f2a36',
          background: '#0f141b',
        }}
      />
      <p className="muted" style={{ marginTop: 6 }}>
        {result.schema_version === 2
          ? 'Heterogeneous entities are replayed on the Cesium clock.'
          : 'Interceptor (teal) vs threat (orange), replayed on the Cesium clock.'}{' '}
        Play / pause / scrub with the controls. Tokenless OpenStreetMap imagery on
        the WGS-84 ellipsoid; no Cesium ion token required. Geodetic positions are
        an ENU→lat/lon/alt projection about origin {lat0Fmt(result)}.
      </p>
    </div>
  );
}

function lat0Fmt(result: SimResult): string {
  return `${result.origin.lat0_deg.toFixed(4)}°, ${result.origin.lon0_deg.toFixed(4)}°`;
}
