"use client";

import { useEffect, useState } from "react";
import Link from "@/components/ui/Link";
import waitlist from "@content/waitlist.json";

type Status = "idle" | "sending" | "done" | "invalid" | "server";

/**
 * The confirm button on /waitlist/confirm. Confirming needs a press (a POST), so email link scanners that open
 * the link don't confirm on the person's behalf. The token is removed from the address bar at once.
 */
export function WaitlistConfirm({ token }: { token: string }) {
  const t = waitlist.confirm;
  const valid = /^[0-9a-f]{64}$/.test(token);
  const [status, setStatus] = useState<Status>(valid ? "idle" : "invalid");

  useEffect(() => {
    window.history.replaceState(null, "", "/waitlist/confirm");
  }, []);

  async function confirm() {
    setStatus("sending");
    try {
      const res = await fetch("/api/waitlist/confirm", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ token }),
      });
      setStatus(res.ok ? "done" : res.status === 400 ? "invalid" : "server");
    } catch {
      setStatus("server");
    }
  }

  if (status === "done") {
    return (
      <div className="waitlist">
        <div className="waitlist__card waitlist__done" role="status">
          <span className="waitlist__check" aria-hidden="true">
            <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" strokeWidth="2.4" strokeLinecap="round" strokeLinejoin="round">
              <path d="M5 12.5l4.5 4.5L19 7.5" />
            </svg>
          </span>
          <h2>{t.done.title}</h2>
          <p>{t.done.body}</p>
        </div>
      </div>
    );
  }

  if (status === "invalid") {
    return (
      <div className="waitlist">
        <div className="waitlist__card">
          <p className="waitlist__error" role="alert">{t.invalid}</p>
          <Link className="btn btn--primary waitlist__submit" href="/waitlist">
            {t.retry}
          </Link>
        </div>
      </div>
    );
  }

  return (
    <div className="waitlist">
      <div className="waitlist__card">
        {status === "server" && <p className="waitlist__error" role="alert">{t.server}</p>}
        <button type="button" className="btn btn--primary btn--lg waitlist__submit" onClick={confirm} disabled={status === "sending"}>
          {status === "sending" ? t.sending : t.button}
        </button>
      </div>
    </div>
  );
}
