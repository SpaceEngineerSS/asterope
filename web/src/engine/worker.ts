/// <reference lib="webworker" />

import init, {
  Engine,
  advancePointing,
  attitudeErrorArcsec,
  centroidValidation,
  decodeFits,
  defaultSensor,
  defaultSolver,
  iodText,
  pointingQuaternion,
  tdmText,
  wcsText,
  stressSensor,
  stressValues,
  wahbaValidation,
} from '../wasm/asterope_wasm.js';
import {
  decodeCentroidRow,
  decodeDesign,
  decodeDetect,
  decodeField,
  decodeIndexInfo,
  decodeMission,
  decodeProgress,
  decodeRso,
  decodeSensor,
  decodeSolve,
  decodeSolver,
  decodeStack,
  decodeTrackEvent,
  decodeTrials,
  decodeTruth,
  decodeWahba,
  encodeDesign,
  encodeMission,
  encodeSensor,
  encodeSolver,
} from './decode';
import type { Job, Request, Response, StreakOptions } from './protocol';
import type {
  AttitudeError,
  CameraSpec,
  FrameResult,
  IndexInfo,
  Pointing,
  Quaternion,
  RsoResult,
  SolveResult,
  SolverParams,
  StackInfo,
  TrackEvent,
  TrialClass,
  TrialOutcome,
  WcsText,
} from './types';

declare const self: DedicatedWorkerGlobalScope;

const TRIALS_PER_BATCH = 5;

let engine: Engine | null = null;
/**
 * A second engine that keeps the built-in catalog, for the validation
 * suites: their numbers are the ones the command line gives, whatever
 * catalog the benches were given.
 */
let reference: Engine | null = null;
let epoch = 2000;
const cancelled = new Set<number>();

/** Terrestrial time less UTC, seconds, since 2017. */
const TT_LESS_UTC = 69.184;
/** Julian date of the Unix epoch. */
const UNIX_EPOCH_JD = 2440587.5;

function post(message: Response, transfer: Transferable[] = []): void {
  self.postMessage(message, transfer);
}

function requireEngine(): Engine {
  if (engine === null) {
    throw new Error('engine is not initialized');
  }
  return engine;
}

function referenceEngine(): Engine {
  reference ??= new Engine(epoch);
  return reference;
}

/**
 * Measures the streaks of the frame the engine holds and sorts them with
 * the attitude just found.
 */
function measureStreaks(
  active: Engine,
  solver: SolverParams,
  solve: SolveResult,
  pixelScaleDeg: number,
  options: StreakOptions,
): RsoResult | null {
  const attitude = solve.attitude;
  if (!attitude) {
    return null;
  }
  const k = solve.intrinsics;
  const jdUtc = options.jdUtc;
  const found = decodeRso(
    active.rso(
      encodeSolver(solver),
      Float64Array.from(attitude.q),
      Float64Array.of(k.fx, k.fy, k.cx, k.cy, k.k1, k.equidistant ? 1 : 0, k.k2),
      Float64Array.of(options.exposure, jdUtc === null ? 0 : jdUtc + TT_LESS_UTC / 86400),
      Float64Array.from(attitude.matches.flatMap((m) => [m.detection, m.mag])),
    ),
  );
  let tdm: string | null = null;
  let iod: string | null = null;
  if (jdUtc !== null && found.objects.length > 0) {
    // One frame gives where each object was at the middle of the exposure, whichever way it went.
    const rows = Float64Array.from(found.objects.flatMap((o) => [jdUtc, o.middleDeg[0], o.middleDeg[1], o.magnitude ?? NaN]));
    tdm = tdmText(rows, UNIX_EPOCH_JD + Date.now() / 86_400_000, 'ASTEROPE WORKBENCH', 'OBJECT');
    iod = iodText(rows, 0, 0.1 * options.exposure, pixelScaleDeg);
  }
  return { ...found, exposure: options.exposure, jdUtc, tdm, iod };
}

function yieldToMessages(): Promise<void> {
  return new Promise((resolve) => {
    setTimeout(resolve, 0);
  });
}

function configure(camera: CameraSpec, active: Engine = requireEngine()): { info: IndexInfo; indexMs: number } {
  const start = performance.now();
  const info = decodeIndexInfo(
    active.configure(
      camera.width,
      camera.height,
      camera.fovDeg,
      Float64Array.of(...camera.distortion, camera.equidistant ? 1 : 0),
      camera.scaleSpan,
      camera.currentEpoch,
    ),
  );
  return { info, indexMs: info.rebuilt ? performance.now() - start : 0 };
}

function toQuaternion(values: ArrayLike<number>): Quaternion {
  return [values[0] ?? 0, values[1] ?? 0, values[2] ?? 0, values[3] ?? 1];
}

interface Truth {
  pointing: Pointing;
}

interface SearchOptions {
  /** Job id, used to report progress and to honour cancellation. */
  id: number;
  unknownFov: boolean;
}

interface TrackOptions {
  trackDt: number;
  /** Unsolved frames coasted over before a new search. */
  maxMisses: number;
}

const SCALES_PER_STEP = 6;
const SEQUENCE_MAX_MISSES = 3;

async function solveCurrentFrame(
  camera: CameraSpec,
  solver: SolverParams,
  info: IndexInfo,
  renderMs: number,
  indexMs: number,
  truth: Truth | null,
  search: SearchOptions | TrackOptions | null,
  stack: StackInfo | null = null,
  streaks: StreakOptions | null = null,
  active: Engine = requireEngine(),
): Promise<FrameResult> {
  const solverBuffer = encodeSolver(solver);

  let start = performance.now();
  const detect = decodeDetect(active.detect(solverBuffer));
  const detectMs = performance.now() - start;

  start = performance.now();
  let stopped = false;
  let track: TrackEvent | null = null;
  let solve;
  if (search === null) {
    solve = decodeSolve(active.identify(solverBuffer));
  } else if ('trackDt' in search) {
    const buffer = active.trackStep(solverBuffer, search.trackDt, search.maxMisses);
    solve = decodeSolve(buffer);
    track = decodeTrackEvent(buffer);
  } else {
    active.beginSearch(solverBuffer, search.unknownFov);
    for (;;) {
      const { done, progress } = decodeProgress(active.stepSearch(SCALES_PER_STEP));
      if (done) {
        break;
      }
      post({ type: 'progress', id: search.id, progress });
      await yieldToMessages();
      if (cancelled.delete(search.id)) {
        stopped = true;
        break;
      }
    }
    solve = decodeSolve(active.searchResult());
  }
  const identifyMs = performance.now() - start;

  const truthQ = truth
    ? toQuaternion(pointingQuaternion(truth.pointing.raDeg, truth.pointing.decDeg, truth.pointing.rollDeg))
    : null;
  let error: AttitudeError | null = null;
  if (solve.attitude && truthQ) {
    const e = attitudeErrorArcsec(Float64Array.from(solve.attitude.q), Float64Array.from(truthQ));
    error = { crossArcsec: e[0] ?? NaN, rollArcsec: e[1] ?? NaN, totalArcsec: e[2] ?? NaN };
  }

  const overlayQ = solve.attitude?.q ?? truthQ;
  const k = solve.intrinsics;
  const field = overlayQ
    ? decodeField(
        active.field(Float64Array.from(overlayQ), Float64Array.of(k.fx, k.fy, k.cx, k.cy, k.k1, k.equidistant ? 1 : 0, k.k2), active.catalogLimit()),
      )
    : [];

  const camera_ = Float64Array.of(k.fx, k.fy, k.cx, k.cy, k.k1, k.equidistant ? 1 : 0, k.k2);
  const keywords = (bottomFirst: boolean) =>
    wcsText(Float64Array.from(solve.attitude?.q ?? []), camera_, camera.width, camera.height, bottomFirst);
  let wcs: WcsText | null = null;
  if (solve.attitude) {
    try {
      wcs = { top: keywords(false), bottom: keywords(true) };
    } catch {
      // A lens the polynomials cannot follow leaves the frame without keywords.
      wcs = null;
    }
  }

  return {
    width: camera.width,
    height: camera.height,
    pixels: active.frame(),
    index: info,
    detect,
    solve,
    field,
    wcs,
    rso: streaks ? measureStreaks(active, solver, solve, info.pixelScaleArcsec / 3600, streaks) : null,
    truth: decodeTruth(active.truth()),
    truthPointing: truth?.pointing ?? null,
    truthQ,
    error,
    timing: { renderMs, detectMs, identifyMs, indexMs },
    stopped,
    track,
    stack,
  };
}

/** The suites and the replay of their trials run on the built-in catalog. */
const REFERENCE_JOBS: ReadonlySet<Job['kind']> = new Set(['trial', 'monteCarlo', 'stress']);

async function run(id: number, job: Job): Promise<void> {
  const active = REFERENCE_JOBS.has(job.kind) ? referenceEngine() : requireEngine();
  switch (job.kind) {
    case 'synthetic': {
      const { info, indexMs } = configure(job.camera);
      let pointing = job.pointing;
      if (job.sequence?.reset) {
        active.trackReset();
      } else if (job.sequence) {
        const { rateXDeg, rateYDeg, rateZDeg } = job.sensor;
        const next = advancePointing(
          Float64Array.of(pointing.raDeg, pointing.decDeg, pointing.rollDeg),
          Float64Array.of(rateXDeg, rateYDeg, rateZDeg),
          job.sequence.dt,
        );
        pointing = { raDeg: next[0] ?? 0, decDeg: next[1] ?? 0, rollDeg: next[2] ?? 0 };
      }
      const start = performance.now();
      active.render(pointing.raDeg, pointing.decDeg, pointing.rollDeg, encodeSensor(job.sensor), job.seed);
      const renderMs = performance.now() - start;
      const frame = await solveCurrentFrame(
        job.camera,
        job.solver,
        info,
        renderMs,
        indexMs,
        { pointing },
        job.sequence ? { trackDt: job.sequence.dt, maxMisses: SEQUENCE_MAX_MISSES } : null,
      );
      post({ type: 'frame', id, frame }, [frame.pixels.buffer]);
      return;
    }
    case 'trial': {
      const { info, indexMs } = configure(job.camera, active);
      const start = performance.now();
      const setup = active.renderTrial(job.masterSeed, job.trial, encodeSensor(job.sensor), job.disturbances);
      const renderMs = performance.now() - start;
      const pointing = { raDeg: setup[0] ?? 0, decDeg: setup[1] ?? 0, rollDeg: setup[2] ?? 0 };
      const frame = await solveCurrentFrame(job.camera, job.solver, info, renderMs, indexMs, { pointing }, null, null, null, active);
      post({ type: 'replay', id, replay: { frame, sensor: decodeSensor(setup, 3) } }, [frame.pixels.buffer]);
      return;
    }
    case 'image': {
      const { info, indexMs } = configure(job.camera);
      if (job.pixels) {
        active.loadFrame(job.pixels);
      }
      const frame = await solveCurrentFrame(
        job.camera,
        job.solver,
        info,
        0,
        indexMs,
        null,
        { id, unknownFov: job.unknownFov },
        null,
        job.streaks ?? null,
      );
      post({ type: 'frame', id, frame }, [frame.pixels.buffer]);
      return;
    }
    case 'video': {
      const { info, indexMs } = configure(job.camera);
      if (job.reset) {
        active.trackReset();
        active.stackReset();
      }
      const start = performance.now();
      const stack = decodeStack(active.stackFrame(job.pixels, job.stackDepth, encodeSolver(job.solver)));
      const stackMs = performance.now() - start;
      const frame = await solveCurrentFrame(
        job.camera,
        job.solver,
        info,
        stackMs,
        indexMs,
        null,
        // Video frames can repeat or jump, so a miss is searched at once instead of coasted over.
        job.unknownFov ? { id, unknownFov: true } : { trackDt: job.dt, maxMisses: 0 },
        stack,
      );
      post({ type: 'frame', id, frame }, [frame.pixels.buffer]);
      return;
    }
    case 'monteCarlo': {
      configure(job.camera, active);
      const sensor = encodeSensor(job.sensor);
      const solver = encodeSolver(job.solver);
      const end = job.firstTrial + job.trials;
      for (let first = job.firstTrial; first < end; first += TRIALS_PER_BATCH) {
        if (cancelled.delete(id)) {
          post({ type: 'trials', id, outcomes: [], done: true });
          return;
        }
        const count = Math.min(TRIALS_PER_BATCH, end - first);
        const rows = active.monteCarlo(job.masterSeed, first, count, sensor, solver, job.disturbances);
        const done = first + count >= end;
        post({ type: 'trials', id, outcomes: decodeTrials(rows, first), done });
        await yieldToMessages();
      }
      return;
    }
    case 'stress': {
      configure(job.camera, active);
      const base = encodeSensor(job.sensor);
      const solver = encodeSolver(job.solver);
      const values = stressValues(job.parameter);
      for (const [index, value] of values.entries()) {
        const sensor = stressSensor(base, job.parameter, value);
        const outcomes: TrialOutcome[] = [];
        for (let first = 0; first < job.trialsPerStep; first += TRIALS_PER_BATCH) {
          if (cancelled.delete(id)) {
            post({ type: 'stress', id, step: null, steps: values.length, done: true });
            return;
          }
          const count = Math.min(TRIALS_PER_BATCH, job.trialsPerStep - first);
          outcomes.push(...decodeTrials(active.monteCarlo(job.masterSeed, first, count, sensor, solver, false), first));
          await yieldToMessages();
        }
        const solved = outcomes
          .filter((o) => o.class === 'success' || o.class === 'inaccurate')
          .map((o) => o.crossArcsec)
          .sort((a, b) => a - b);
        const tally = (wanted: TrialClass) => outcomes.filter((o) => o.class === wanted).length;
        post({
          type: 'stress',
          id,
          steps: values.length,
          done: index === values.length - 1,
          step: {
            value,
            trials: outcomes.length,
            success: tally('success'),
            falsePositive: tally('falsePositive'),
            noSolution: tally('noSolution'),
            inaccurate: tally('inaccurate'),
            crossMedianArcsec: solved[Math.floor(solved.length / 2)] ?? NaN,
          },
        });
      }
      return;
    }
    case 'centroid': {
      const total = job.psfSigmas.length * job.peakSnrs.length;
      let finished = 0;
      for (const peakSnr of job.peakSnrs) {
        for (const psfSigma of job.psfSigmas) {
          if (cancelled.delete(id)) {
            return;
          }
          const seeds = peakSnr === null ? 1 : job.seeds;
          const values = centroidValidation(
            psfSigma,
            peakSnr ?? -1,
            job.phases,
            seeds,
            job.method === 'cog' ? 0 : 1,
            job.seed,
          );
          finished += 1;
          post({
            type: 'centroid',
            id,
            row: decodeCentroidRow(values, psfSigma, peakSnr),
            done: finished === total,
          });
          await yieldToMessages();
        }
      }
      return;
    }
    case 'design': {
      const report = decodeDesign(active.design(encodeDesign(job.spec)));
      post({ type: 'design', id, report }, [report.counts.buffer]);
      return;
    }
    case 'mission': {
      const spec = encodeMission(job.spec);
      const buffer = job.spec.tle ? active.missionTle(job.spec.tle[0], job.spec.tle[1], spec) : active.mission(spec);
      post({ type: 'mission', id, report: decodeMission(buffer) });
      return;
    }
    case 'catalog': {
      // An empty array stands for the built-in catalog.
      active.setCatalog(job.bytes ? new Uint8Array(job.bytes) : new Uint8Array(0));
      post({ type: 'catalog', id, size: active.catalogSize(), limit: active.catalogLimit() });
      return;
    }
    case 'wahba': {
      post({ type: 'wahba', id, result: decodeWahba(wahbaValidation(job.cases, job.seed)) });
      return;
    }
    case 'fits': {
      const decoded = decodeFits(new Uint8Array(job.bytes));
      const pixels = decoded.slice(2);
      post({ type: 'fits', id, width: decoded[0] ?? 0, height: decoded[1] ?? 0, pixels }, [pixels.buffer]);
      return;
    }
  }
}

function describe(error: unknown): string {
  return error instanceof Error ? error.message : String(error);
}

let queue: Promise<void> = Promise.resolve();

self.onmessage = (event: MessageEvent<Request>) => {
  const request = event.data;
  switch (request.type) {
    case 'init':
      queue = queue.then(async () => {
        try {
          await init();
          epoch = request.epochYear;
          engine = new Engine(request.epochYear);
          post({
            type: 'ready',
            defaults: {
              catalogSize: engine.catalogSize(),
              catalogLimit: engine.catalogLimit(),
              sensor: decodeSensor(defaultSensor()),
              solver: decodeSolver(defaultSolver()),
            },
          });
        } catch (error) {
          post({ type: 'fatal', message: describe(error) });
        }
      });
      return;
    case 'cancel':
      cancelled.add(request.id);
      return;
    case 'job':
      queue = queue.then(async () => {
        try {
          await run(request.id, request.job);
        } catch (error) {
          post({ type: 'error', id: request.id, message: describe(error) });
        } finally {
          cancelled.delete(request.id);
        }
      });
  }
};
