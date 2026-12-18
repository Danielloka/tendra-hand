import { NextResponse } from "next/server";

/**
 * Waitlist sign-up. The browser posts here (same origin, so the CSP stays as
 * it is); this route calls the Supabase function `public.join_waitlist`, the
 * only thing the publishable key may do: it can add a sign-up but never read
 * the list (the table lives in the `private` schema). Repeat emails get the
 * same "ok" so the form can't be used to check who signed up.
 *
 * Env (Vercel → Settings → Environment Variables, and website/.env.local):
 *   SUPABASE_URL, SUPABASE_PUBLISHABLE_KEY
 */

const ROLES = ["lab", "company", "hobbyist", "education", "other"] as const;
const INTERESTS = ["kit", "assembled", "following"] as const;
const BUDGETS = ["under_500", "500_1500", "1500_3000", "3000_6000", "over_6000", "unsure"] as const;
const EMAIL = /^[^@\s]+@[^@\s]+\.[^@\s]+$/;

const str = (v: unknown, max: number) => (typeof v === "string" ? v.trim().slice(0, max) : "");
const oneOf = <T extends string>(v: unknown, list: readonly T[]): T | null => (list.includes(v as T) ? (v as T) : null);

export async function POST(req: Request) {
  const url = process.env.SUPABASE_URL;
  const key = process.env.SUPABASE_PUBLISHABLE_KEY;
  if (!url || !key) {
    console.error("waitlist: SUPABASE_URL / SUPABASE_PUBLISHABLE_KEY not set");
    return NextResponse.json({ error: "server" }, { status: 503 });
  }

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

  const res = await fetch(`${url}/rest/v1/rpc/join_waitlist`, {
    method: "POST",
    headers: { "Content-Type": "application/json", apikey: key, Authorization: `Bearer ${key}` },
    body: JSON.stringify({
      p_email: email,
      p_role: role,
      p_interest: interest,
      p_budget: oneOf(body.budget, BUDGETS),
      p_country: str(body.country, 80) || null,
      p_note: str(body.note, 1000) || null,
      p_source: str(body.source, 80) || null,
      p_consent: true,
    }),
    cache: "no-store",
  });

  // The database caps new sign-ups per 10 minutes (join_waitlist raises PT429 → HTTP 429).
  if (res.status === 429) return NextResponse.json({ error: "busy" }, { status: 429 });
  if (!res.ok) {
    // Log only the status and error code, never the body: a constraint error could echo the email.
    const err = (await res.json().catch(() => ({}))) as { code?: string };
    console.error("waitlist: supabase", res.status, err.code ?? "");
    return NextResponse.json({ error: "server" }, { status: 502 });
  }
  return NextResponse.json({ ok: true });
}
