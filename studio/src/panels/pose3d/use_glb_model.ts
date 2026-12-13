// React hook managing a 3D viewport GLB model (field or robot): bridge
// capability auto-loading with AbortController cleanup, local file overrides,
// race-safe async parsing, and deterministic GPU resource disposal on swap or
// unmount (REQ-DEV-42, REQ-DEV-56).

import {useEffect, useRef, useState} from 'react';
import type * as THREE from 'three';

import {
  GlbModelLoader,
  MAX_GLB_MODEL_BYTES,
  type GlbModelSource
} from './glb_model';

export type GlbModelOrigin = 'none'|'bridge'|'file';

export type UseGlbModelOptions = {
  isBrowser: boolean;
  bridgeHttpUrl: string|null;
  parse(glb: ArrayBuffer): Promise<THREE.Group>;
  autoLoad(
      bridgeHttpUrl: string,
      loader: Pick<GlbModelLoader, 'load'>,
      options?: {signal?: AbortSignal}):
      Promise<{availableUrl: string|null; loaded: boolean}>;
  fetchSource(
      url: string,
      options?: {signal?: AbortSignal}): Promise<GlbModelSource|null>;
  errorMessage: string;
};

export type GlbModelController = {
  model: THREE.Group|null;
  origin: GlbModelOrigin;
  bridgeUrl: string|null;
  error: string;
  revision: number;
  clear(): void;
  reloadBridge(): Promise<void>;
  loadFile(file: GlbModelSource): Promise<void>;
};

export function useGlbModel(options: UseGlbModelOptions): GlbModelController {
  const {isBrowser, bridgeHttpUrl, parse, autoLoad, fetchSource, errorMessage} = options;
  const [model, setModel] = useState<THREE.Group|null>(null);
  const [origin, setOrigin] = useState<GlbModelOrigin>('none');
  const [bridgeUrl, setBridgeUrl] = useState<string|null>(null);
  const [error, setError] = useState('');
  const [revision, setRevision] = useState(0);

  const loaderRef = useRef<GlbModelLoader|null>(null);
  const pendingOriginRef = useRef<'bridge'|'file'>('file');
  const originRef = useRef<GlbModelOrigin>('none');
  originRef.current = origin;

  useEffect(() => {
    const loader = new GlbModelLoader(
        {
          onLoad(scene) {
            setModel(scene);
            setOrigin(pendingOriginRef.current);
            setError('');
            setRevision(r => r + 1);
          },
          onError(message) {
            setError(message);
          }
        },
        parse,
        MAX_GLB_MODEL_BYTES,
        errorMessage);
    loaderRef.current = loader;
    return () => {
      loaderRef.current = null;
      loader.destroy();
    };
  }, [parse, errorMessage]);

  useEffect(() => {
    loaderRef.current?.retain(model);
  }, [model]);

  useEffect(() => {
    if (!isBrowser || !bridgeHttpUrl) {
      setBridgeUrl(null);
      if (originRef.current === 'bridge') {
        setModel(null);
        setOrigin('none');
        setRevision(r => r + 1);
      }
      return;
    }
    const controller = new AbortController();
    const loader = loaderRef.current;
    if (!loader) return;
    void (async () => {
      const result = await autoLoad(bridgeHttpUrl, {
        async load(source) {
          if (controller.signal.aborted || originRef.current === 'file') return;
          pendingOriginRef.current = 'bridge';
          await loader.load(source);
        }
      }, {
        signal: controller.signal
      });
      if (controller.signal.aborted) return;
      setBridgeUrl(result.availableUrl);
    })();
    return () => {
      controller.abort();
    };
  }, [isBrowser, bridgeHttpUrl, autoLoad]);

  const clear = () => {
    loaderRef.current?.cancel();
    setModel(null);
    setOrigin('none');
    setError('');
    setRevision(r => r + 1);
  };

  const reloadBridge = async () => {
    if (!bridgeUrl || !loaderRef.current) return;
    const source = await fetchSource(bridgeUrl);
    if (!source) {
      setError(errorMessage);
      return;
    }
    pendingOriginRef.current = 'bridge';
    await loaderRef.current.load(source);
  };

  const loadFile = async (file: GlbModelSource) => {
    pendingOriginRef.current = 'file';
    await loaderRef.current?.load(file);
  };

  return {
    model,
    origin,
    bridgeUrl,
    error,
    revision,
    clear,
    reloadBridge,
    loadFile
  };
}
