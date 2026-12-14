import { useState } from 'react';

import type { FrameResult } from '../engine/types';
import { annotatedPng } from '../lib/annotate';
import { download, downloadBlob, frameFits, matchesCsv, solutionJson, wcsText } from '../lib/export';
import type { Stretch } from '../lib/stretch';
import type { OverlayOptions } from '../state/store';

/** What the picture of the frame is drawn with: the layers and stretch on screen. */
export interface Annotation {
  overlay: OverlayOptions;
  stretch: Stretch;
  distortion: readonly [number, number, number, number, number];
}

interface Props {
  frame: FrameResult | null;
  /** Base name for the saved files. */
  name: string;
  /** Returns a link that reproduces the current bench, when the bench supports one. */
  shareLink?: () => string;
  annotation?: Annotation;
}

export function ExportBar({ frame, name, shareLink, annotation }: Props) {
  const [copied, setCopied] = useState(false);
  const solved = frame?.solve.attitude != null;

  const copyLink = () => {
    if (!shareLink) {
      return;
    }
    void navigator.clipboard.writeText(shareLink()).then(() => {
      setCopied(true);
      setTimeout(() => {
        setCopied(false);
      }, 1500);
    });
  };

  return (
    <div className="export" role="group" aria-label="Export">
      <button
        type="button"
        className="button"
        disabled={!frame}
        title="Solution, calibration and matched stars"
        onClick={() => {
          if (frame) {
            download(`${name}.json`, solutionJson(frame, name), 'application/json');
          }
        }}
      >
        JSON
      </button>
      <button
        type="button"
        className="button"
        disabled={!solved}
        title="Matched stars, one row each"
        onClick={() => {
          if (frame) {
            download(`${name}-stars.csv`, matchesCsv(frame), 'text/csv');
          }
        }}
      >
        CSV
      </button>
      <button
        type="button"
        className="button"
        disabled={!solved}
        title="FITS WCS keywords of the solution, with the lens as SIP polynomials"
        onClick={() => {
          const text = frame ? wcsText(frame) : null;
          if (text) {
            download(`${name}.wcs.txt`, text, 'text/plain');
          }
        }}
      >
        WCS
      </button>
      <button
        type="button"
        className="button"
        disabled={!frame}
        title="The frame as a 16-bit FITS image, with the WCS when solved"
        onClick={() => {
          if (frame) {
            download(`${name}.fits`, frameFits(frame), 'application/fits');
          }
        }}
      >
        FITS
      </button>
      {annotation ? (
        <button
          type="button"
          className="button"
          disabled={!frame}
          title="The frame as a picture, with the layers that are switched on and a line of telemetry"
          onClick={() => {
            if (frame) {
              const { overlay, stretch, distortion } = annotation;
              void annotatedPng(frame, overlay, stretch, { distortion, highlight: null }, name).then((blob) => {
                downloadBlob(`${name}-annotated.png`, blob);
              });
            }
          }}
        >
          PNG
        </button>
      ) : null}
      {shareLink ? (
        <button type="button" className="button" title="Copy a link that reproduces this bench" onClick={copyLink}>
          {copied ? 'Copied' : 'Link'}
        </button>
      ) : null}
    </div>
  );
}
