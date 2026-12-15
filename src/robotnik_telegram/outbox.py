"""Durable, FIFO Telegram outbox with per-operation delivery tracking."""
import os
import sqlite3
import threading
import time


class Outbox:
    def __init__(self, path, max_pending, batch_size, batch_interval, message_interval, retry_interval):
        path = os.path.expanduser(path)
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        self.db = sqlite3.connect(path, timeout=30, check_same_thread=False)
        self.lock = threading.RLock()
        self.max_pending, self.batch_size = max_pending, batch_size
        self.batch_interval, self.message_interval, self.retry_interval = batch_interval, message_interval, retry_interval
        with self.db:
            self.db.execute('PRAGMA journal_mode=WAL')
            self.db.execute('PRAGMA foreign_keys=ON')
            self.db.execute('CREATE TABLE IF NOT EXISTS jobs (id INTEGER PRIMARY KEY, created REAL NOT NULL, status TEXT NOT NULL, sent_at REAL)')
            self.db.execute('''CREATE TABLE IF NOT EXISTS operations (
                id INTEGER PRIMARY KEY, job_id INTEGER NOT NULL REFERENCES jobs(id) ON DELETE CASCADE,
                recipient TEXT NOT NULL, kind TEXT NOT NULL, name TEXT, content BLOB NOT NULL,
                status TEXT NOT NULL DEFAULT 'pending', attempts INTEGER NOT NULL DEFAULT 0,
                last_attempt REAL, next_attempt REAL NOT NULL DEFAULT 0, sent_at REAL, last_error TEXT)''')
            self.db.execute('CREATE TABLE IF NOT EXISTS metadata (key TEXT PRIMARY KEY, value REAL NOT NULL)')

    def enqueue(self, recipients, text, files, now=None):
        now = time.time() if now is None else now
        with self.lock, self.db:
            if self.db.execute("SELECT count(*) FROM jobs WHERE status='pending'").fetchone()[0] >= self.max_pending:
                return None
            job = self.db.execute("INSERT INTO jobs(created,status) VALUES (?, 'pending')", (now,)).lastrowid
            for recipient in recipients:
                self.db.execute("INSERT INTO operations(job_id,recipient,kind,content) VALUES (?,?,'text',?)", (job, recipient, text.encode('utf-8')))
                for name, content in files:
                    self.db.execute("INSERT INTO operations(job_id,recipient,kind,name,content) VALUES (?,?,'file',?,?)", (job, recipient, name, content))
            return job

    def count(self):
        with self.lock:
            return self.db.execute("SELECT count(*) FROM jobs WHERE status='pending'").fetchone()[0]

    def cleanup(self, now=None):
        now = time.time() if now is None else now
        with self.lock, self.db:
            self.db.execute('DELETE FROM jobs WHERE created <= ?', (now - 30 * 86400,))

    def next(self, now=None):
        now = time.time() if now is None else now
        with self.lock:
            times = dict(self.db.execute("SELECT key,value FROM metadata WHERE key IN ('last_attempt','batch_until')"))
            if now < times.get('last_attempt', -float('inf')) + self.message_interval or now < times.get('batch_until', 0):
                return None
            row = self.db.execute("""SELECT o.id,o.next_attempt
                FROM operations o JOIN jobs j ON j.id=o.job_id
                WHERE j.status='pending' AND o.status='pending' AND j.created > ? ORDER BY j.id,o.id LIMIT 1""", (now - 30 * 86400,)).fetchone()
            if not row or row[1] > now:
                return None
            return self.db.execute("SELECT id,recipient,kind,name,content FROM operations WHERE id=?", (row[0],)).fetchone()

    def record(self, operation, success, error='', retry_after=0, now=None):
        now = time.time() if now is None else now
        with self.lock, self.db:
            job = self.db.execute('SELECT job_id FROM operations WHERE id=?', (operation,)).fetchone()
            if not job:
                return
            self.db.execute('''UPDATE operations SET attempts=attempts+1,last_attempt=?,next_attempt=?,
                status=?,sent_at=?,last_error=? WHERE id=?''',
                (now, now + max(self.retry_interval, retry_after), 'sent' if success else 'pending', now if success else None, error or None, operation))
            if success and not self.db.execute("SELECT 1 FROM operations WHERE job_id=? AND status='pending' LIMIT 1", job).fetchone():
                self.db.execute("UPDATE jobs SET status='sent',sent_at=? WHERE id=?", (now, job[0]))
            count = self.db.execute("SELECT value FROM metadata WHERE key='batch_count'").fetchone()
            count = int(count[0]) + 1 if count else 1
            self.db.execute("INSERT OR REPLACE INTO metadata VALUES ('last_attempt',?)", (now,))
            if count >= self.batch_size or (not success and retry_after > 0):
                pause = max(self.batch_interval if count >= self.batch_size else 0,
                            retry_after if not success else 0)
                self.db.execute("INSERT OR REPLACE INTO metadata VALUES ('batch_until',?)", (now + pause,))
                if count >= self.batch_size:
                    count = 0
            self.db.execute("INSERT OR REPLACE INTO metadata VALUES ('batch_count',?)", (count,))

    def close(self):
        with self.lock:
            self.db.close()
