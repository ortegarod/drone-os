import type { IncomingMessage, ServerResponse } from 'node:http';
import type { BlockList } from 'node:net';
import type { Duplex } from 'node:stream';

export const DEFAULT_ALLOW_CIDRS: string;
export const SESSION_COOKIE: string;
export const SECURE_SESSION_COOKIE: string;
export const DEFAULT_AUTO_LOGIN_KEY_FILE: string;
export const DEFAULT_WEB_ORIGINS: string;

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

export interface WebAuthOptions extends AuthMiddlewareOptions {
  now?: () => number;
  /** How often expired sessions are ended and live ones re-checked (ms; tests). */
  sweepMs?: number;
  fleetTarget?: string;
  cameraTarget?: string;
}

export interface WebAuth {
  middleware(req: IncomingMessage & { originalUrl?: string }, res: ServerResponse, next: (err?: unknown) => void): void;
  /** Proxies a /api/v1 WebSocket handshake (after the guard); false if the path isn't one. */
  upgrade(req: IncomingMessage, socket: Duplex, head: Buffer): boolean;
  close(): void;
}

export function createWebAuth(options?: WebAuthOptions): WebAuth;

export interface WebOrigins {
  origins: Set<string>;
  hosts: Set<string>;
  hostnames: string[];
}

export function parseWebOrigins(raw?: string, logger?: (message: string) => void): WebOrigins;

export function allowedHostnames(env?: Record<string, string | undefined>): string[];

export type OriginGuard = ((req: IncomingMessage & { originalUrl?: string }, res: ServerResponse, next: (err?: unknown) => void) => void) & {
  upgrade(req: IncomingMessage, socket: Duplex): boolean;
};

export function createOriginGuard(options?: AuthMiddlewareOptions): OriginGuard;

export function rejectUpgrade(socket: Duplex, status: number, detail: string): void;
