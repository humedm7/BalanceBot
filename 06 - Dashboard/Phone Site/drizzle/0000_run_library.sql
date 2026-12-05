CREATE TABLE run_recordings (
  run_id TEXT NOT NULL,
  variant TEXT NOT NULL,
  object_key TEXT NOT NULL,
  digest TEXT NOT NULL,
  captured_ms INTEGER NOT NULL,
  duration_us INTEGER NOT NULL,
  frames INTEGER NOT NULL,
  stop_reason TEXT NOT NULL,
  PRIMARY KEY (run_id, variant),
  CHECK (variant IN ('raw', 'live', 'trial'))
);
--> statement-breakpoint
CREATE INDEX run_recordings_date ON run_recordings (captured_ms DESC);
