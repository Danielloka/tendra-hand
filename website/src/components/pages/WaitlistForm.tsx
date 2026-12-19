"use client";

import { useEffect, useRef, useState, type FormEvent } from "react";
import waitlist from "@content/waitlist.json";
import { getLenis, scrollPaddingTop } from "@/lib/scroll/lenis";

type Status = "idle" | "sending" | "done" | "error";
type ErrorKey = keyof typeof waitlist.errors;

/**
 * Waitlist sign-up (content/waitlist.json). Posts to /api/waitlist. Without JS
 * the form still shows, but the submit button only works with JS; the page
 * text gives the email address as the fallback.
 */
export function WaitlistForm() {
  const { fields: f } = waitlist;
  const [status, setStatus] = useState<Status>("idle");
  const [error, setError] = useState<ErrorKey | null>(null);
  const doneRef = useRef<HTMLDivElement>(null);

  // The "Check your inbox" card is much shorter than the form, so the page shrinks and the message can end up
  // above the screen. Bring it into view (smoothly via Lenis, instantly with reduced motion) and move focus to it.
  useEffect(() => {
    const el = doneRef.current;
    if (status !== "done" || !el) return;
    el.focus({ preventScroll: true });
    const top = el.getBoundingClientRect().top;
    if (top >= scrollPaddingTop() && top < window.innerHeight * 0.6) return;
    const lenis = getLenis();
    if (lenis) lenis.scrollTo(el, { offset: -scrollPaddingTop() });
    else el.scrollIntoView({ block: "start" });
  }, [status]);

  async function onSubmit(e: FormEvent<HTMLFormElement>) {
    e.preventDefault();
    const form = e.currentTarget;
    if (!form.reportValidity()) return;
    const data = new FormData(form);
    const body = {
      email: data.get("email"),
      role: data.get("role"),
      interest: data.get("interest"),
      budget: data.get("budget") || null,
      country: data.get("country"),
      note: data.get("note"),
      consent: data.get("consent") === "on",
      website: data.get("website"),
      source: new URLSearchParams(window.location.search).get("ref") ?? "website",
    };
    setStatus("sending");
    setError(null);
    try {
      const res = await fetch("/api/waitlist", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(body),
      });
      if (res.ok) {
        setStatus("done");
        return;
      }
      const json = (await res.json().catch(() => ({}))) as { error?: string };
      // 429 = rate limited, by the database cap (JSON) or the Vercel Firewall rule (not JSON).
      const key = json.error && json.error in waitlist.errors ? (json.error as ErrorKey) : res.status === 429 ? "busy" : "server";
      setError(key);
    } catch {
      setError("server");
    }
    setStatus("error");
  }

  if (status === "done") {
    return (
      <div className="waitlist">
        <div ref={doneRef} tabIndex={-1} className="waitlist__card waitlist__done" role="status">
          <span className="waitlist__check" aria-hidden="true">
            <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" strokeWidth="2.4" strokeLinecap="round" strokeLinejoin="round">
              <path d="M5 12.5l4.5 4.5L19 7.5" />
            </svg>
          </span>
          <h2>{waitlist.success.title}</h2>
          <p>{waitlist.success.body}</p>
        </div>
      </div>
    );
  }

  return (
    <div className="waitlist" id="join">
      <form className="waitlist__card" onSubmit={onSubmit} noValidate={false} aria-describedby="waitlist-lead">
        <h2 className="waitlist__title">{waitlist.title}</h2>
        <p id="waitlist-lead" className="waitlist__lead">{waitlist.lead}</p>

        <div className="waitlist__field">
          <label htmlFor="wl-email">{f.email.label}</label>
          <input id="wl-email" name="email" type="email" required autoComplete="email" maxLength={254} placeholder={f.email.placeholder} />
        </div>

        <fieldset className="waitlist__field">
          <legend>{f.role.label}</legend>
          <div className="waitlist__choices">
            {f.role.options.map((o) => (
              <label key={o.value} className="waitlist__choice">
                <input type="radio" name="role" value={o.value} required />
                <span>{o.label}</span>
              </label>
            ))}
          </div>
        </fieldset>

        <fieldset className="waitlist__field">
          <legend>{f.interest.label}</legend>
          <div className="waitlist__choices">
            {f.interest.options.map((o) => (
              <label key={o.value} className="waitlist__choice">
                <input type="radio" name="interest" value={o.value} required />
                <span>{o.label}</span>
              </label>
            ))}
          </div>
        </fieldset>

        <div className="waitlist__row">
          <div className="waitlist__field">
            <label htmlFor="wl-budget">{f.budget.label}</label>
            <select id="wl-budget" name="budget" defaultValue="">
              <option value="">{f.budget.placeholder}</option>
              {f.budget.options.map((o) => (
                <option key={o.value} value={o.value}>{o.label}</option>
              ))}
            </select>
          </div>
          <div className="waitlist__field">
            <label htmlFor="wl-country">{f.country.label}</label>
            <input id="wl-country" name="country" type="text" autoComplete="country-name" maxLength={80} placeholder={f.country.placeholder} />
          </div>
        </div>

        <div className="waitlist__field">
          <label htmlFor="wl-note">{f.note.label}</label>
          <textarea id="wl-note" name="note" rows={3} maxLength={1000} placeholder={f.note.placeholder} />
        </div>

        {/* Honeypot: hidden from people and screen readers; bots fill it in. */}
        <div className="waitlist__hp" aria-hidden="true">
          <label>
            Website <input type="text" name="website" tabIndex={-1} autoComplete="off" />
          </label>
        </div>

        <label className="waitlist__consent">
          <input type="checkbox" name="consent" required />
          <span>{f.consent.label}</span>
        </label>

        {status === "error" && error && (
          <p className="waitlist__error" role="alert">{waitlist.errors[error]}</p>
        )}

        <button type="submit" className="btn btn--primary btn--lg waitlist__submit" disabled={status === "sending"}>
          {status === "sending" ? waitlist.sending : waitlist.submit}
        </button>
      </form>
    </div>
  );
}
