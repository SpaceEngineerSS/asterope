/** Julian date (UTC) of a time written as `YYYY-MM-DDThh:mm:ss[.fff]`, or null when it is not one. */
export function julianDateUtc(time: string): number | null {
  const match = /^(\d{4})-(\d{2})-(\d{2})[T ](\d{2}):(\d{2})(?::(\d{2}(?:\.\d+)?))?Z?$/.exec(time.trim());
  if (!match) {
    return null;
  }
  const [year, month, day, hour, minute] = match.slice(1, 6).map(Number) as [number, number, number, number, number];
  const second = Number(match[6] ?? 0);
  const whole = Date.UTC(year, month - 1, day, hour, minute, 0);
  const valid = month >= 1 && month <= 12 && day >= 1 && day <= 31 && hour < 24 && minute < 60 && second < 61;
  return valid && Number.isFinite(whole) ? 2440587.5 + (whole / 1000 + second) / 86400 : null;
}
