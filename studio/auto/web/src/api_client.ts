// Decoupled HTTP transport for `//studio/auto:auto_builder` with clean abort
// handling, structured error classification, and explicit distinction between
// "no backend mounted (static preview)" vs "backend unreachable".

import type {
  EvaluateRequest,
  EvaluateResponse,
  ImportChoreoRequest,
  ImportChoreoResponse,
  PathDeleteRequest,
  PathDeleteResponse,
  PathRenameRequest,
  PathRenameResponse,
  PathSaveRequest,
  PathSaveResponse,
  ProjectResponse,
  ReloadResponse,
  RobotManifestResponse,
  RolloutRequest,
  RolloutResponse,
  RoutineEvaluateRequest,
  RoutineEvaluateResponse,
  RoutineSaveRequest,
  RoutineSaveResponse,
  RoutineValidateRequest,
  RoutineValidateResponse,
} from './types';

export interface AutoApiClient {
  getProject(signal?: AbortSignal): Promise<ProjectResponse>;
  reload(signal?: AbortSignal): Promise<ReloadResponse>;
  evaluate(req: EvaluateRequest, signal?: AbortSignal): Promise<EvaluateResponse>;
  rollout(req: RolloutRequest, signal?: AbortSignal): Promise<RolloutResponse>;
  savePath(req: PathSaveRequest, signal?: AbortSignal): Promise<PathSaveResponse>;
  deletePath(
    req: PathDeleteRequest,
    signal?: AbortSignal,
  ): Promise<PathDeleteResponse>;
  renamePath(
    req: PathRenameRequest,
    signal?: AbortSignal,
  ): Promise<PathRenameResponse>;
  importChoreo(
    req: ImportChoreoRequest,
    signal?: AbortSignal,
  ): Promise<ImportChoreoResponse>;
  validateRoutine(
    req: RoutineValidateRequest,
    signal?: AbortSignal,
  ): Promise<RoutineValidateResponse>;
  saveRoutine(
    req: RoutineSaveRequest,
    signal?: AbortSignal,
  ): Promise<RoutineSaveResponse>;
  evaluateRoutine(
    req: RoutineEvaluateRequest,
    signal?: AbortSignal,
  ): Promise<RoutineEvaluateResponse>;
  getRobotManifest(
    target: string,
    signal?: AbortSignal,
  ): Promise<RobotManifestResponse>;
}

export const AUTO_BUILDER_DEMO_COMMAND =
  'bazel run //studio/auto:auto_builder -- --demo';

const HTTP_STATUS_OK = 200;
const HTTP_STATUS_NOT_FOUND = 404;
const HTTP_STATUS_INTERNAL_ERROR = 500;
const MAX_ERROR_BODY_PREVIEW_CHARS = 180;

export class BackendUnavailableError extends Error {
  readonly status: number | null;
  readonly endpoint: string;
  readonly isStaticNotFound: boolean;

  constructor(
    endpoint: string,
    message: string,
    status: number | null = null,
    isStaticNotFound = false,
  ) {
    super(message);
    this.name = 'BackendUnavailableError';
    this.endpoint = endpoint;
    this.status = status;
    this.isStaticNotFound = isStaticNotFound;
  }
}

export type FetchLike = (
  input: string,
  init?: RequestInit,
) => Promise<{
  ok: boolean;
  status: number;
  headers: {get(name: string): string | null};
  json(): Promise<unknown>;
  text(): Promise<string>;
}>;

export class HttpAutoClient implements AutoApiClient {
  private readonly baseUrl: string;
  private readonly fetchImpl: FetchLike;

  constructor(baseUrl = '', fetchImpl?: FetchLike) {
    this.baseUrl = baseUrl.replace(/\/$/, '');
    this.fetchImpl = fetchImpl ?? ((input, init) => fetch(input, init));
  }

  private async requestJson<T>(
    endpoint: string,
    init?: RequestInit,
  ): Promise<T> {
    const url = `${this.baseUrl}${endpoint}`;
    let res;
    try {
      res = await this.fetchImpl(url, {
        ...init,
        headers: {
          Accept: 'application/json',
          ...(init?.body ? {'Content-Type': 'application/json'} : {}),
          ...(init?.headers ?? {}),
        },
      });
    } catch (err) {
      if (err instanceof DOMException && err.name === 'AbortError') {
        throw err;
      }
      const detail = err instanceof Error ? err.message : String(err);
      throw new BackendUnavailableError(
        endpoint,
        `Backend unreachable at ${endpoint}: ${detail}`,
        null,
        false,
      );
    }

    const contentType = res.headers.get('content-type') ?? '';
    const isJson = contentType.toLowerCase().includes('application/json');

    // Static file server without C++ backend returns 404 HTML/plain text.
    if (res.status === HTTP_STATUS_NOT_FOUND && !isJson) {
      throw new BackendUnavailableError(
        endpoint,
        `No local auto_builder API found at ${endpoint} (HTTP 404). Start demo mode with: ${AUTO_BUILDER_DEMO_COMMAND}`,
        HTTP_STATUS_NOT_FOUND,
        true,
      );
    }

    // Structured API error JSON on HTTP 500 (e.g. `reload_failed`, disk I/O
    // errors) should return the parsed `{ok: false, code, error}` payload
    // rather than misclassifying the backend as offline.
    if (
      res.status === HTTP_STATUS_INTERNAL_ERROR &&
      isJson &&
      endpoint !== '/api/project'
    ) {
      try {
        const parsed = (await res.json()) as unknown;
        if (
          typeof parsed === 'object' &&
          parsed !== null &&
          (parsed as {ok?: unknown}).ok === false
        ) {
          return parsed as T;
        }
      } catch {
        // Fall through to BackendUnavailableError on malformed JSON.
      }
      throw new BackendUnavailableError(
        endpoint,
        `Backend returned HTTP ${HTTP_STATUS_INTERNAL_ERROR} for ${endpoint}`,
        res.status,
        false,
      );
    }

    if (
      res.status >= HTTP_STATUS_INTERNAL_ERROR ||
      (res.status === HTTP_STATUS_NOT_FOUND && endpoint === '/api/project')
    ) {
      let bodyMsg = '';
      try {
        bodyMsg = (await res.text()).slice(0, MAX_ERROR_BODY_PREVIEW_CHARS);
      } catch {
        // ignore read error
      }
      const isStatic404 = res.status === HTTP_STATUS_NOT_FOUND;
      const hint = isStatic404
        ? `. Start demo mode with: ${AUTO_BUILDER_DEMO_COMMAND}`
        : '';
      throw new BackendUnavailableError(
        endpoint,
        `Backend returned HTTP ${res.status} for ${endpoint}${bodyMsg ? `: ${bodyMsg}` : ''}${hint}`,
        res.status,
        isStatic404,
      );
    }

    if (!isJson) {
      const isStaticHtml =
        res.status === HTTP_STATUS_OK || res.status === HTTP_STATUS_NOT_FOUND;
      const hint = isStaticHtml
        ? `. Start demo mode with: ${AUTO_BUILDER_DEMO_COMMAND}`
        : '';
      throw new BackendUnavailableError(
        endpoint,
        `Unexpected non-JSON response (${res.status}) from ${endpoint}${hint}`,
        res.status,
        isStaticHtml,
      );
    }

    return (await res.json()) as T;
  }

  getProject(signal?: AbortSignal): Promise<ProjectResponse> {
    return this.requestJson<ProjectResponse>('/api/project', {
      method: 'GET',
      signal,
    });
  }

  reload(signal?: AbortSignal): Promise<ReloadResponse> {
    return this.requestJson<ReloadResponse>('/api/reload', {
      method: 'POST',
      body: '{}',
      signal,
    });
  }

  evaluate(
    req: EvaluateRequest,
    signal?: AbortSignal,
  ): Promise<EvaluateResponse> {
    return this.requestJson<EvaluateResponse>('/api/evaluate', {
      method: 'POST',
      body: JSON.stringify(req),
      signal,
    });
  }

  rollout(
    req: RolloutRequest,
    signal?: AbortSignal,
  ): Promise<RolloutResponse> {
    return this.requestJson<RolloutResponse>('/api/rollout', {
      method: 'POST',
      body: JSON.stringify(req),
      signal,
    });
  }

  savePath(
    req: PathSaveRequest,
    signal?: AbortSignal,
  ): Promise<PathSaveResponse> {
    return this.requestJson<PathSaveResponse>('/api/path/save', {
      method: 'POST',
      body: JSON.stringify(req),
      signal,
    });
  }

  deletePath(
    req: PathDeleteRequest,
    signal?: AbortSignal,
  ): Promise<PathDeleteResponse> {
    return this.requestJson<PathDeleteResponse>('/api/path/delete', {
      method: 'POST',
      body: JSON.stringify(req),
      signal,
    });
  }

  renamePath(
    req: PathRenameRequest,
    signal?: AbortSignal,
  ): Promise<PathRenameResponse> {
    return this.requestJson<PathRenameResponse>('/api/path/rename', {
      method: 'POST',
      body: JSON.stringify(req),
      signal,
    });
  }

  importChoreo(
    req: ImportChoreoRequest,
    signal?: AbortSignal,
  ): Promise<ImportChoreoResponse> {
    return this.requestJson<ImportChoreoResponse>('/api/path/import-choreo', {
      method: 'POST',
      body: JSON.stringify(req),
      signal,
    });
  }

  validateRoutine(
    req: RoutineValidateRequest,
    signal?: AbortSignal,
  ): Promise<RoutineValidateResponse> {
    return this.requestJson<RoutineValidateResponse>('/api/routine/validate', {
      method: 'POST',
      body: JSON.stringify(req),
      signal,
    });
  }

  saveRoutine(
    req: RoutineSaveRequest,
    signal?: AbortSignal,
  ): Promise<RoutineSaveResponse> {
    return this.requestJson<RoutineSaveResponse>('/api/routine/save', {
      method: 'POST',
      body: JSON.stringify(req),
      signal,
    });
  }

  evaluateRoutine(
    req: RoutineEvaluateRequest,
    signal?: AbortSignal,
  ): Promise<RoutineEvaluateResponse> {
    return this.requestJson<RoutineEvaluateResponse>('/api/routine/evaluate', {
      method: 'POST',
      body: JSON.stringify(req),
      signal,
    });
  }

  getRobotManifest(
    target: string,
    signal?: AbortSignal,
  ): Promise<RobotManifestResponse> {
    return this.requestJson<RobotManifestResponse>(
      `/api/robot/manifest?target=${encodeURIComponent(target)}`,
      {method: 'GET', signal},
    );
  }
}
