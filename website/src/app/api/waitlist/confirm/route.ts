import { NextResponse } from "next/server";
import { rpc } from "@/lib/server/waitlist";

/**
 * Confirms a waitlist sign-up. The /waitlist/confirm page posts the token from the emailed link here when the
 * person presses "Confirm" (a POST, so mail scanners that open links don't confirm on their own).
 */
export async function POST(req: Request) {
  const body = (await req.json().catch(() => null)) as { token?: unknown } | null;
  const token = typeof body?.token === "string" ? body.token : "";
  if (!/^[0-9a-f]{64}$/.test(token)) return NextResponse.json({ error: "invalid" }, { status: 400 });

  const res = await rpc<boolean>("waitlist_confirm", { p_token: token });
  if (!res.ok) return NextResponse.json({ error: "server" }, { status: 502 });
  return res.data ? NextResponse.json({ ok: true }) : NextResponse.json({ error: "invalid" }, { status: 400 });
}
