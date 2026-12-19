import { after, NextResponse } from "next/server";
import { rpc, sendConfirmEmail } from "@/lib/server/waitlist";

/**
 * Waitlist sign-up (double opt-in). The browser posts here (same origin, so the CSP stays as it is). This route
 * calls the Supabase function `public.waitlist_signup` with the server-only secret key; it returns a one-time
 * token when a "confirm your email" message should go out, and the route emails it through Resend. The sign-up
 * only counts once the link is clicked (/waitlist/confirm). Repeat emails get the same "ok", so the form can't be
 * used to check who signed up. Env: see src/lib/server/waitlist.ts.
 */

const ROLES = ["lab", "company", "hobbyist", "education", "other"] as const;
const INTERESTS = ["kit", "assembled", "following"] as const;
const BUDGETS = ["under_500", "500_1500", "1500_3000", "3000_6000", "over_6000", "unsure"] as const;
const EMAIL = /^[^@\s]+@[^@\s]+\.[^@\s]+$/;

const str = (v: unknown, max: number) => (typeof v === "string" ? v.trim().slice(0, max) : "");
const oneOf = <T extends string>(v: unknown, list: readonly T[]): T | null => (list.includes(v as T) ? (v as T) : null);

export async function POST(req: Request) {
  let body: Record<string, unknown>;
  try {
    const raw: unknown = await req.json();
    // `null`, a number or an array is valid JSON but not a form: reject it instead of crashing.
    if (!raw || typeof raw !== "object" || Array.isArray(raw)) throw new Error("not an object");
    body = raw as Record<string, unknown>;
  } catch {
    return NextResponse.json({ error: "required" }, { status: 400 });
  }

  // Honeypot: a hidden field people never fill in. Bots that do get a quiet "ok".
  if (str(body.website, 200)) return NextResponse.json({ ok: true });

  const email = str(body.email, 254);
  if (!EMAIL.test(email)) return NextResponse.json({ error: "email" }, { status: 400 });
  const role = oneOf(body.role, ROLES);
  const interest = oneOf(body.interest, INTERESTS);
  if (!role || !interest || body.consent !== true) return NextResponse.json({ error: "required" }, { status: 400 });

  const res = await rpc<string | null>("waitlist_signup", {
    p_email: email,
    p_role: role,
    p_interest: interest,
    p_budget: oneOf(body.budget, BUDGETS),
    p_country: str(body.country, 80) || null,
    p_note: str(body.note, 1000) || null,
    p_source: str(body.source, 80) || null,
    p_consent: true,
  });

  // The database caps sign-ups and confirmation emails (waitlist_signup raises PT429 → HTTP 429).
  if (!res.ok) return NextResponse.json({ error: res.status === 429 ? "busy" : "server" }, { status: res.status === 429 ? 429 : 502 });

  // null = no email needed (already confirmed, or one was sent minutes ago). The email goes out after the answer,
  // so every sign-up gets the same "ok" at the same speed: timing can't reveal who is on the list. If Resend
  // fails, it is logged and the person can sign up again 10 minutes later for a new link.
  const token = res.data;
  if (token) after(() => sendConfirmEmail(email, token));
  return NextResponse.json({ ok: true });
}
