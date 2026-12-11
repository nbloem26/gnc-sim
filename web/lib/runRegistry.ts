import type { ReplayRun, RunProvenance } from './multiRun';
import type { SimSeed } from './types';
import { makeReplayRun, stableRunId } from './multiRun';

const DATABASE = 'gncsim-local-runs';
const STORE = 'runs';
const VERSION = 1;

interface StoredRun {
  id: string;
  label: string;
  result: ReplayRun['result'];
  provenance: RunProvenance;
  updated_at: string;
  run_id?: number;
  name?: string | null;
  scenario?: string;
  model?: string;
  model_tier?: string | null;
  seed?: SimSeed;
  config_hash?: string;
  git_revision?: string;
  git_dirty?: boolean;
  git_version?: string;
  config_schema_version?: number;
  status?: string;
  created_utc?: string;
  completed_utc?: string | null;
  tags?: string[];
}

export interface LocalRegistryEntry extends StoredRun {}

export interface RegistryArtifact {
  artifact_id: number;
  run_id: number;
  kind: string;
  path: string;
  sha256: string | null;
  size_bytes: number | null;
  payload?: unknown;
  availability?: 'available' | 'missing' | 'corrupt';
}

export interface RegistryRunMetadata {
  run_id: number;
  experiment_id: number | null;
  campaign_id: number | null;
  kind: string;
  name: string | null;
  scenario: string;
  model: string;
  model_tier: string | null;
  seed: SimSeed;
  config_hash: string;
  git_revision: string;
  git_dirty: boolean;
  git_version: string;
  config_schema_version: number;
  status: string;
  created_utc: string;
  completed_utc: string | null;
  tags: string[];
  artifacts: RegistryArtifact[];
}

export interface RegistryExportDocument {
  schema_version: 2;
  runs: RegistryRunMetadata[];
  experiments?: unknown[];
}

export interface RegistryDiagnostic {
  run_id: number;
  label: string;
  message: string;
  availability?: 'missing' | 'corrupt';
}

export interface RegistryResolution {
  runs: ReplayRun[];
  diagnostics: RegistryDiagnostic[];
}

function isRecord(value: unknown): value is Record<string, unknown> {
  return typeof value === 'object' && value !== null;
}

export function isRegistryExport(value: unknown): boolean {
  return Array.isArray(value)
    || (isRecord(value) && typeof value.run_id === 'number')
    || (isRecord(value) && value.schema_version === 2 && Array.isArray(value.runs));
}

function registryRuns(value: unknown): RegistryRunMetadata[] {
  if (Array.isArray(value)) return value as RegistryRunMetadata[];
  if (isRecord(value) && typeof value.run_id === 'number') return [value as unknown as RegistryRunMetadata];
  if (isRecord(value) && value.schema_version === 2 && Array.isArray(value.runs)) {
    return value.runs as RegistryRunMetadata[];
  }
  throw new Error('Invalid local registry export: expected schema_version 2 wrapper, bare RunMeta object, or RunMeta array.');
}

export function resolveRegistryExport(
  value: unknown,
  imported_at = new Date().toISOString(),
): RegistryResolution {
  const registryEntries = registryRuns(value);
  const runs: ReplayRun[] = [];
  const diagnostics: RegistryDiagnostic[] = [];
  const seenIds = new Set<number>();
  for (const [index, runValue] of registryEntries.entries()) {
    if (!isRecord(runValue)
      || typeof runValue.run_id !== 'number'
      || !Number.isInteger(runValue.run_id)
      || (typeof runValue.name !== 'string' && runValue.name !== null)
      || (typeof runValue.experiment_id !== 'number' && runValue.experiment_id !== null)
      || (typeof runValue.campaign_id !== 'number' && runValue.campaign_id !== null)
      || typeof runValue.kind !== 'string'
      || typeof runValue.scenario !== 'string'
      || typeof runValue.model !== 'string'
      || (typeof runValue.model_tier !== 'string' && runValue.model_tier !== null)
      || (typeof runValue.seed !== 'number' && typeof runValue.seed !== 'string')
      || typeof runValue.config_hash !== 'string'
      || typeof runValue.git_revision !== 'string'
      || typeof runValue.git_dirty !== 'boolean'
      || typeof runValue.git_version !== 'string'
      || !Number.isInteger(runValue.config_schema_version)
      || typeof runValue.status !== 'string'
      || typeof runValue.created_utc !== 'string'
      || (typeof runValue.completed_utc !== 'string' && runValue.completed_utc !== null)
      || !Array.isArray(runValue.tags)
      || !runValue.tags.every((tag) => typeof tag === 'string')
      || !Array.isArray(runValue.artifacts)
      || !runValue.artifacts.every((artifact) => isRecord(artifact)
        && Number.isInteger(artifact.artifact_id)
        && Number.isInteger(artifact.run_id)
        && typeof artifact.kind === 'string'
        && typeof artifact.path === 'string'
        && (artifact.sha256 === null || typeof artifact.sha256 === 'string')
        && (artifact.size_bytes === null
          || typeof artifact.size_bytes === 'number' && Number.isInteger(artifact.size_bytes)))) {
      throw new Error(`Invalid local registry export: runs[${index}] is malformed.`);
    }
    const run = runValue as unknown as RegistryRunMetadata;
    if (seenIds.has(run.run_id)) {
      throw new Error(`Invalid local registry export: duplicate run_id ${run.run_id}.`);
    }
    seenIds.add(run.run_id);
    const label = run.name ?? `${run.scenario} · ${run.model} · run ${run.run_id}`;
    if (run.status.toLowerCase() !== 'success') {
      diagnostics.push({
        run_id: run.run_id,
        label,
        message: `Run is ${run.status}; only completed successful runs can be replayed.`,
        availability: 'missing',
      });
      continue;
    }
    const payloadArtifacts = run.artifacts.filter((artifact) => artifact.payload !== undefined);
    if (!payloadArtifacts.length) {
      const refs = run.artifacts.map((artifact) => artifact.path).filter(Boolean);
      diagnostics.push({
        run_id: run.run_id,
        label,
        message: refs.length
          ? `No inline payload; referenced artifact${refs.length === 1 ? '' : 's'} require an explicit file load: ${refs.join(', ')}.`
          : 'Run has no result payload or result artifact reference.',
        availability: 'missing',
      });
      continue;
    }
    const payloadErrors: string[] = [];
    let resolved = false;
    for (const payloadArtifact of payloadArtifacts) {
      try {
        const payload = payloadArtifact.payload;
        const identity = `${run.run_id}:${run.config_hash}:${JSON.stringify(payload)}`;
        runs.push(makeReplayRun(`registry-${run.run_id}-${stableRunId(identity)}`, label, payload, {
          source: 'local-registry',
          imported_at,
          git_sha: run.git_revision,
          config_hash: run.config_hash,
          schema_version: run.config_schema_version,
          run_id: run.run_id,
          experiment_id: run.experiment_id,
          campaign_id: run.campaign_id,
          kind: run.kind,
          name: run.name,
          scenario: run.scenario,
          model: run.model,
          model_tier: run.model_tier,
          seed: run.seed,
          git_revision: run.git_revision,
          git_dirty: run.git_dirty,
          git_version: run.git_version,
          config_schema_version: run.config_schema_version,
          status: run.status,
          created_utc: run.created_utc,
          completed_utc: run.completed_utc,
          tags: [...run.tags],
          artifacts: run.artifacts.map(({ artifact_id, run_id, kind, path, sha256, size_bytes }) => ({
            artifact_id, run_id, kind, path, sha256, size_bytes,
          })),
          notes: `RunDB run ${run.run_id} · status ${run.status}`,
        }));
        resolved = true;
        break;
      } catch (error) {
        payloadErrors.push(error instanceof Error ? error.message : String(error));
      }
    }
    if (!resolved) {
      diagnostics.push({
        run_id: run.run_id,
        label,
        message: payloadErrors.join(' '),
        availability: 'corrupt',
      });
    }
  }
  return {
    runs: runs.sort((a, b) => Number(b.id.match(/registry-(\d+)/)?.[1] ?? 0)
      - Number(a.id.match(/registry-(\d+)/)?.[1] ?? 0)),
    diagnostics,
  };
}

export interface LocalRunRegistry {
  list(): Promise<LocalRegistryEntry[]>;
  get(id: string): Promise<LocalRegistryEntry | null>;
  resolve(id: string): Promise<LocalRegistryEntry | null>;
  put(run: ReplayRun): Promise<void>;
  remove(id: string): Promise<void>;
}

const memory = new Map<string, LocalRegistryEntry>();

function openDatabase(): Promise<IDBDatabase> {
  return new Promise((resolve, reject) => {
    if (typeof indexedDB === 'undefined') {
      reject(new Error('IndexedDB is unavailable in this browser.'));
      return;
    }
    const request = indexedDB.open(DATABASE, VERSION);
    request.onupgradeneeded = () => {
      if (!request.result.objectStoreNames.contains(STORE)) {
        request.result.createObjectStore(STORE, { keyPath: 'id' });
      }
    };
    request.onsuccess = () => resolve(request.result);
    request.onerror = () => reject(request.error ?? new Error('Unable to open the local run registry.'));
  });
}

async function withStore<T>(mode: IDBTransactionMode, action: (store: IDBObjectStore) => IDBRequest<T>): Promise<T> {
  const database = await openDatabase();
  return new Promise((resolve, reject) => {
    const transaction = database.transaction(STORE, mode);
    const request = action(transaction.objectStore(STORE));
    request.onsuccess = () => resolve(request.result);
    request.onerror = () => reject(request.error ?? new Error('Local run registry operation failed.'));
    transaction.oncomplete = () => database.close();
    transaction.onerror = () => reject(transaction.error ?? new Error('Local run registry transaction failed.'));
  });
}

export const localRunRegistry: LocalRunRegistry = {
  async list() {
    try {
      const entries = await withStore<StoredRun[]>('readonly', (store) => store.getAll());
      return entries.sort((a, b) => (b.run_id ?? -1) - (a.run_id ?? -1)
        || b.updated_at.localeCompare(a.updated_at));
    } catch {
      return Array.from(memory.values()).sort((a, b) => b.updated_at.localeCompare(a.updated_at));
    }
  },

  async get(id) {
    try {
      return (await withStore<StoredRun | undefined>('readonly', (store) => store.get(id))) ?? null;
    } catch {
      return memory.get(id) ?? null;
    }
  },

  async resolve(id) {
    return this.get(id);
  },

  async put(run) {
    const entry: StoredRun = {
      id: run.id,
      label: run.label,
      result: run.result,
      provenance: {
        ...run.provenance,
        tags: run.provenance.tags ? [...run.provenance.tags] : undefined,
        artifacts: run.provenance.artifacts?.map((artifact) => ({ ...artifact })),
      },
      updated_at: new Date().toISOString(),
      run_id: run.provenance.run_id,
      status: run.provenance.status,
      git_revision: run.provenance.git_sha,
      config_hash: run.provenance.config_hash,
      config_schema_version: run.provenance.schema_version,
      name: run.label,
      seed: run.result.seed,
    };
    memory.set(run.id, entry);
    try {
      await withStore<IDBValidKey>('readwrite', (store) => store.put(entry));
    } catch {
      // The in-memory fallback keeps the registry usable in restricted/private browsers.
    }
  },

  async remove(id) {
    memory.delete(id);
    try {
      await withStore<undefined>('readwrite', (store) => store.delete(id));
    } catch {
      // Removing from the fallback map above is sufficient when IndexedDB is unavailable.
    }
  },
};

export function replayRunFromEntry(entry: LocalRegistryEntry): ReplayRun {
  return makeReplayRun(entry.id, entry.label, entry.result, {
    ...entry.provenance,
    source: 'local-registry',
  });
}
