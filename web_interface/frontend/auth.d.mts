import type { IncomingMessage, ServerResponse } from 'node:http';
import type { BlockList } from 'node:net';

export const DEFAULT_ALLOW_CIDRS: string;
export const SESSION_COOKIE: string;

export interface AuthMiddlewareOptions {
  env?: Record<string, string | undefined>;
  logger?: (message: string) => void;
}

export function parseAllowCidrs(raw?: string, logger?: (message: string) => void): BlockList;

export function isPeerAllowed(
  remoteAddress: string | undefined,
  allowListOrRaw?: BlockList | string,
  logger?: (message: string) => void
): boolean;

export function createAuthMiddleware(
  options?: AuthMiddlewareOptions
): (req: IncomingMessage & { originalUrl?: string }, res: ServerResponse, next: (err?: unknown) => void) => void;
