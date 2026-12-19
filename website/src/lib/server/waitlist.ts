import waitlist from "@content/waitlist.json";
import { siteUrl } from "@/lib/site";

/**
 * Server-only helpers for the waitlist. Import them only from route handlers and server components: they read secrets.
 *
 * Env (Vercel → Settings → Environment Variables, Production + Preview, and website/.env.local):
 *   SUPABASE_URL          https://huxihhgidbeemlbhkfrt.supabase.co
 *   SUPABASE_SECRET_KEY   sb_secret_… (Supabase → Project Settings → API Keys). Server-only: never NEXT_PUBLIC_.
 *   RESEND_API_KEY        re_… (resend.com → API Keys, "Sending access" for tendrahand.com only)
 *   WAITLIST_EMAIL_FROM   optional, default "Tendra Hand <waitlist@tendrahand.com>" (a verified Resend domain)
 *   CRON_SECRET           any long random string; Vercel sends it to /api/cron/waitlist
 */

export type RpcResult<T> = { ok: true; data: T } | { ok: false; status: number; code: string };

/** Call a Supabase database function with the secret key (service_role). Logs only status and error code. */
export async function rpc<T>(name: string, args: Record<string, unknown>): Promise<RpcResult<T>> {
  const url = process.env.SUPABASE_URL;
  const key = process.env.SUPABASE_SECRET_KEY;
  if (!url || !key) {
    console.error("waitlist: SUPABASE_URL / SUPABASE_SECRET_KEY not set");
    return { ok: false, status: 503, code: "env" };
  }
  const res = await fetch(`${url}/rest/v1/rpc/${name}`, {
    method: "POST",
    // The gateway turns an sb_secret_ apikey into the service_role JWT by itself.
    headers: { "Content-Type": "application/json", apikey: key },
    body: JSON.stringify(args),
    cache: "no-store",
  });
  if (!res.ok) {
    // Never log the body: a constraint error could echo the email.
    const err = (await res.json().catch(() => ({}))) as { code?: string };
    console.error("waitlist: supabase", name, res.status, err.code ?? "");
    return { ok: false, status: res.status, code: err.code ?? "" };
  }
  return { ok: true, data: (await res.json().catch(() => null)) as T };
}

const esc = (s: string) => s.replace(/[&<>"']/g, (c) => `&#${c.charCodeAt(0)};`);

/** Send the "confirm your email" message through Resend. True if Resend accepted it. */
export async function sendConfirmEmail(to: string, token: string): Promise<boolean> {
  const key = process.env.RESEND_API_KEY;
  if (!key) {
    console.error("waitlist: RESEND_API_KEY not set");
    return false;
  }
  const t = waitlist.confirmEmail;
  const link = `${siteUrl}/waitlist/confirm?token=${token}`;
  const text = `${t.greeting}\n\n${t.body}\n\n${t.button}: ${link}\n\n${t.ignore}\n\n${t.signature}`;
  const html = `<!doctype html><html><body style="margin:0;padding:24px;background:#f5f5f7;font-family:-apple-system,BlinkMacSystemFont,'Segoe UI',Roboto,Helvetica,Arial,sans-serif;color:#1d1d1f">
<div style="max-width:480px;margin:0 auto;background:#fff;border-radius:16px;padding:32px">
<p style="margin:0 0 16px;font-size:17px;font-weight:600">${esc(t.greeting)}</p>
<p style="margin:0 0 24px;font-size:15px;line-height:1.5">${esc(t.body)}</p>
<p style="margin:0 0 24px"><a href="${esc(link)}" style="display:inline-block;background:#0066cc;color:#fff;text-decoration:none;font-size:15px;font-weight:600;padding:12px 22px;border-radius:999px">${esc(t.button)}</a></p>
<p style="margin:0 0 16px;font-size:13px;line-height:1.5;color:#6e6e73">${esc(t.ignore)}</p>
<p style="margin:0;font-size:13px;color:#6e6e73">${esc(t.signature)}</p>
</div></body></html>`;

  const res = await fetch("https://api.resend.com/emails", {
    method: "POST",
    headers: { "Content-Type": "application/json", Authorization: `Bearer ${key}` },
    body: JSON.stringify({
      from: process.env.WAITLIST_EMAIL_FROM || "Tendra Hand <waitlist@tendrahand.com>",
      to: [to],
      reply_to: "tendrahand@gmail.com",
      subject: t.subject,
      text,
      html,
    }),
    cache: "no-store",
  });
  if (!res.ok) {
    const err = (await res.json().catch(() => ({}))) as { name?: string };
    console.error("waitlist: resend", res.status, err.name ?? "");
    return false;
  }
  return true;
}
