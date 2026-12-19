import { NextResponse } from "next/server";
import { rpc } from "@/lib/server/waitlist";

/**
 * Twice-weekly Vercel cron job (vercel.json → crons). It keeps the free Supabase project awake (it pauses after
 * 7 days without API requests) and deletes sign-ups never confirmed within 14 days (waitlist_housekeeping).
 * Vercel sends `Authorization: Bearer $CRON_SECRET`; anything else gets 401.
 */
export async function GET(req: Request) {
  const secret = process.env.CRON_SECRET;
  if (!secret || req.headers.get("authorization") !== `Bearer ${secret}`) {
    return NextResponse.json({ error: "unauthorized" }, { status: 401 });
  }
  const res = await rpc<number>("waitlist_housekeeping", {});
  if (!res.ok) return NextResponse.json({ error: "server" }, { status: 502 });
  return NextResponse.json({ ok: true, deleted: res.data });
}
