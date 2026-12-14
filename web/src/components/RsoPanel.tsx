import type { RsoResult } from '../engine/types';
import { fixed } from '../lib/format';
import { download } from '../lib/export';

interface Props {
  rso: RsoResult;
  /** Base name of the saved files. */
  name: string;
}

/** What crossed the field during the exposure, and the files that report it. */
export function RsoPanel({ rso, name }: Props) {
  const others = [
    rso.starTrails > 0 ? `${rso.starTrails} star trail${rso.starTrails === 1 ? '' : 's'}` : null,
    rso.planets > 0 ? `${rso.planets} planet${rso.planets === 1 ? '' : 's'}` : null,
    rso.particleTracks > 0 ? `${rso.particleTracks} particle track${rso.particleTracks === 1 ? '' : 's'}` : null,
    rso.cutByEdge > 0 ? `${rso.cutByEdge} cut by the edge` : null,
  ].filter((part) => part !== null);
  const dated = rso.jdUtc !== null;

  return (
    <section className="group rso">
      <header className="group__head">
        <h2>Objects</h2>
        <span className="group__aside">{rso.objects.length} moved against the stars</span>
      </header>
      {rso.objects.length === 0 ? (
        <p className="empty">No streak moved against the stars.</p>
      ) : (
        <table className="data data--rso">
          <thead>
            <tr>
              <th scope="col">#</th>
              <th scope="col">RA (&deg;)</th>
              <th scope="col">Dec (&deg;)</th>
              <th scope="col">&Prime;/s</th>
              <th scope="col">mag</th>
            </tr>
          </thead>
          <tbody>
            {rso.objects.map((object, index) => (
              // The middle of the streak: where the object was at the middle of the exposure.
              <tr key={`${object.endsPx[0][0]}-${object.endsPx[0][1]}`}>
                <th scope="row">{index + 1}</th>
                <td>{fixed(object.middleDeg[0], 4)}</td>
                <td>{fixed(object.middleDeg[1], 4)}</td>
                <td>{fixed(object.rateArcsecS, 0)}</td>
                <td>{fixed(object.magnitude ?? NaN, 1)}</td>
              </tr>
            ))}
          </tbody>
        </table>
      )}
      {others.length > 0 ? <p className="hint">Left out: {others.join(', ')}.</p> : null}
      <p className="hint">
        One frame gives the two ends of a streak and not their order; the position listed is the middle, at the middle
        of the {fixed(rso.exposure, 3)} s exposure.
        {dated ? '' : ' Enter the time of the exposure to write the files.'}
      </p>
      <div className="export" role="group" aria-label="Observation files">
        <button
          type="button"
          className="button"
          disabled={rso.tdm === null}
          title="CCSDS tracking data message: right ascension and declination of each object"
          onClick={() => {
            if (rso.tdm !== null) {
              download(`${name}.tdm`, rso.tdm, 'text/plain');
            }
          }}
        >
          TDM
        </button>
        <button
          type="button"
          className="button"
          disabled={rso.iod === null}
          title="IOD observation lines, one for each object"
          onClick={() => {
            if (rso.iod !== null) {
              download(`${name}.iod.txt`, rso.iod, 'text/plain');
            }
          }}
        >
          IOD
        </button>
      </div>
    </section>
  );
}
