// Camera viewport (V1): MJPEG stream with unencoded topic, object-detector bounding boxes,
// last-frame retention, and the 2-second VIDEO LOST rule.
import React, { useEffect, useRef, useState } from 'react';
import type { FleetDrone } from '../api/fleet';
import { EmptyState, Icons, StatusBadge } from '../components/ui';
import { VIDEO_LOST_MS } from './status';

export interface VideoStatus {
  live: boolean;
  lost: boolean;
  lostSec: number | null;
}

interface Props {
  drone: string;
  det?: FleetDrone['detections'];
  onStatusChange?: (drone: string, st: VideoStatus) => void;
  onSwap?: () => void;
  swapLabel?: string;
  expanded?: boolean;
}

const CameraView: React.FC<Props> = ({ drone, det, onStatusChange, onSwap, swapLabel, expanded = false }) => {
  const wrapRef = useRef<HTMLDivElement>(null);
  const imgRef = useRef<HTMLImageElement>(null);
  const canvasRef = useRef<HTMLCanvasElement>(null);

  const [attempt, setAttempt] = useState(0);
  const [streamConnected, setStreamConnected] = useState(false);
  const [hadFrame, setHadFrame] = useState(false);
  const lastFrameMsRef = useRef<number | null>(null);
  const connectStartedMsRef = useRef<number>(Date.now());
  const [nowMs, setNowMs] = useState(() => Date.now());

  useEffect(() => {
    setStreamConnected(false);
    setHadFrame(false);
    lastFrameMsRef.current = null;
    connectStartedMsRef.current = Date.now();
    setAttempt(0);
  }, [drone]);

  // Periodic tick to snapshot last live MJPEG frame onto backing canvas and enforce 2s loss rule.
  useEffect(() => {
    const t = setInterval(() => {
      const now = Date.now();
      setNowMs(now);
      const img = imgRef.current;
      if (streamConnected && img && img.complete && img.naturalWidth > 0) {
        lastFrameMsRef.current = now;
        const cvs = canvasRef.current;
        if (cvs) {
          if (cvs.width !== img.naturalWidth || cvs.height !== img.naturalHeight) {
            cvs.width = img.naturalWidth;
            cvs.height = img.naturalHeight;
          }
          try {
            const ctx = cvs.getContext('2d');
            ctx?.drawImage(img, 0, 0);
          } catch {
            // Ignore canvas draw errors if tainted
          }
        }
      }
    }, 400);
    return () => clearInterval(t);
  }, [streamConnected]);

  const elapsedSinceConnect = nowMs - connectStartedMsRef.current;
  const elapsedSinceFrame = lastFrameMsRef.current != null ? nowMs - lastFrameMsRef.current : null;
  const isVideoLost =
    !streamConnected
      ? (hadFrame ? (elapsedSinceFrame ?? VIDEO_LOST_MS) >= VIDEO_LOST_MS : elapsedSinceConnect >= VIDEO_LOST_MS)
      : (elapsedSinceFrame != null && elapsedSinceFrame >= VIDEO_LOST_MS);

  const lostSec = elapsedSinceFrame != null
    ? Math.max(2, Math.floor(elapsedSinceFrame / 1000))
    : null;

  useEffect(() => {
    if (!drone || !onStatusChange) return;
    onStatusChange(drone, {
      live: streamConnected && !isVideoLost,
      lost: isVideoLost,
      lostSec,
    });
  }, [drone, streamConnected, isVideoLost, lostSec, onStatusChange]);

  const toggleFullScreen = () => {
    const el = wrapRef.current;
    if (!el) return;
    if (document.fullscreenElement) {
      document.exitFullscreen().catch(() => {});
    } else if (el.requestFullscreen) {
      el.requestFullscreen().catch(() => {});
    }
  };

  if (!drone) {
    return (
      <div className="cc-camera empty">
        <EmptyState title="No drone selected" detail="Select a drone to view its live camera stream." />
      </div>
    );
  }

  const shown = (det?.objects || []).filter(o => o.confirmed !== false);
  // Keep topic unencoded for web_video_server.
  const src = `/camera/stream?topic=/${drone}/camera&type=mjpeg&width=640&height=480&quality=50&r=${attempt}`;
  const isLive = streamConnected && !isVideoLost;
  const { Maximize2, Minimize2, Fullscreen } = Icons;

  return (
    <div ref={wrapRef} className="cc-camera">
      <canvas
        ref={canvasRef}
        className="cc-camera-lastframe"
        style={{ display: hadFrame ? 'block' : 'none' }}
      />
      <img
        ref={imgRef}
        key={src}
        src={src}
        alt={`${drone} camera`}
        style={{ opacity: isLive ? 1 : 0 }}
        onLoad={() => {
          const t = Date.now();
          lastFrameMsRef.current = t;
          setStreamConnected(true);
          setHadFrame(true);
        }}
        onError={() => {
          setStreamConnected(false);
          setTimeout(() => setAttempt(a => a + 1), 2000);
        }}
      />

      {/* Top-left HUD badge */}
      <div className="cc-camera-hud-left">
        {isLive ? (
          <span className="cc-camera-live">
            <span className="cc-camera-live-dot" aria-hidden />
            LIVE
          </span>
        ) : (
          <StatusBadge state="warn" label={isVideoLost ? 'VIDEO LOST' : 'CONNECTING'} />
        )}
        <span className="cc-camera-tag">
          <span className="mono">{drone}</span> · front camera · <span className="mono">—</span>
        </span>
      </div>

      {/* Top-right Swap / Fullscreen icon tools */}
      <div className="cc-camera-hud-right">
        {onSwap && (
          <button
            type="button"
            className="cc-camera-icon-btn"
            onClick={onSwap}
            title={swapLabel || 'Switch camera / split layout'}
            aria-label={swapLabel || 'Switch camera / split layout'}
          >
            {expanded ? <Minimize2 className="ui-icon--sm" /> : <Maximize2 className="ui-icon--sm" />}
          </button>
        )}
        <button
          type="button"
          className="cc-camera-icon-btn"
          onClick={toggleFullScreen}
          title="Toggle full screen"
          aria-label="Toggle full screen"
        >
          <Fullscreen className="ui-icon--sm" />
        </button>
      </div>

      {/* Center reticle when live */}
      {isLive && <div className="cc-camera-reticle" aria-hidden />}

      {/* Bottom-left camera / detector status tag */}
      <div className="cc-camera-hud-bottom">
        <span className="cc-camera-tag">
          Gimbal <span className="mono">—</span> · Zoom <span className="mono">1×</span>
          {isLive && det && (
            <>
              {' · '}
              {shown.length ? (
                <>
                  <span className="mono">{shown.length}</span> detected
                </>
              ) : (
                'detector active'
              )}
              {det.fps ? (
                <>
                  {' · '}
                  <span className="mono">{det.fps.toFixed(0)}</span> fps
                </>
              ) : null}
            </>
          )}
        </span>
      </div>

      {/* Video lost overlay (after 2 s without a frame) */}
      {isVideoLost && (
        <div className="cc-camera-lost-overlay" role="status">
          <div className="cc-camera-lost-box">
            <StatusBadge state="warn" label="VIDEO LOST" />
            <span>
              {lostSec != null ? (
                <>
                  Last frame <span className="mono">{lostSec} s</span> ago
                </>
              ) : (
                <>
                  No camera frame (&gt;<span className="mono">2 s</span>)
                </>
              )}
            </span>
          </div>
        </div>
      )}

      {/* Object detector boxes */}
      {isLive && det && (
        <div className="cc-det" title="Confirmed onboard object detections">
          {shown.map((o, i) => (
            <div
              key={i}
              className={`cc-det-box det-${o.label.replace(/[^a-z]/gi, '')}`}
              style={{
                left: `${o.box[0] * 100}%`,
                top: `${o.box[1] * 100}%`,
                width: `${(o.box[2] - o.box[0]) * 100}%`,
                height: `${(o.box[3] - o.box[1]) * 100}%`,
              }}
            >
              <span>
                {o.label} <b className="mono">{Math.round(o.score * 100)}%</b>
              </span>
            </div>
          ))}
        </div>
      )}
    </div>
  );
};

export default CameraView;
