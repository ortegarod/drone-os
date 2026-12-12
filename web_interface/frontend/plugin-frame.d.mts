import type { IncomingMessage, ServerResponse } from 'node:http';
import type { Plugin } from 'vite';

export const FRAME_PAGE: string;
export function buildPluginFrame(): Promise<Record<string, Buffer>>;
export function pluginFrameBuild(): Plugin;
export function frameCsp(origin: string): string;
export function createPluginFrameMiddleware(options?: {
  dev?: boolean;
  env?: Record<string, string | undefined>;
}): (req: IncomingMessage, res: ServerResponse, next: (err?: unknown) => void) => void;
