import type { Metadata } from "next";
import waitlist from "@content/waitlist.json";
import { PageHero } from "@/components/pages/PageHero";
import { WaitlistConfirm } from "@/components/pages/WaitlistConfirm";

export const metadata: Metadata = {
  title: waitlist.confirm.title,
  // A personal link from an email: never index it, and never send the token on as a referrer.
  robots: { index: false, follow: false, googleBot: { index: false, follow: false } },
  referrer: "no-referrer",
};

/** Landing page of the "confirm your email" link: /waitlist/confirm?token=… */
export default async function WaitlistConfirmPage({ searchParams }: { searchParams: Promise<{ token?: string | string[] }> }) {
  const { token } = await searchParams;
  const { kicker, title, lead } = waitlist.confirm;
  return (
    <PageHero narrow kicker={kicker} title={title} lead={lead}>
      <WaitlistConfirm token={typeof token === "string" ? token : ""} />
    </PageHero>
  );
}
