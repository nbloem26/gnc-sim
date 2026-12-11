import type { ReplayRun } from './multiRun';
import { OVERLAY_LIMIT, resultStart_s } from './multiRun';

export interface TimelineHandle<T> {
  timeline?: { zoomTo: (start: T, stop: T) => unknown } | null;
}

export function zoomTimelineIfPresent<T>(
  viewer: TimelineHandle<T>,
  start: T,
  stop: T,
): boolean {
  if (!viewer.timeline) return false;
  viewer.timeline.zoomTo(start, stop);
  return true;
}

export interface PrimaryReconciliation {
  runs: ReplayRun[];
  visibleRunIds: Set<string>;
  primaryId: string;
  time_s: number;
}

export function reconcilePrimaryRun(
  runs: ReplayRun[],
  previousPrimaryId: string,
  nextPrimary: ReplayRun,
): PrimaryReconciliation {
  const addedOverlays = runs.filter((run) => run.id !== previousPrimaryId && run.id !== nextPrimary.id);
  const reconciled = [nextPrimary, ...addedOverlays].slice(0, OVERLAY_LIMIT);
  return {
    runs: reconciled,
    visibleRunIds: new Set(reconciled.map((run) => run.id)),
    primaryId: nextPrimary.id,
    time_s: resultStart_s(nextPrimary.result),
  };
}
