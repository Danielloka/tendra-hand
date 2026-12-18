import waitlist from "@content/waitlist.json";
import Link from "./Link";
import "./waitlist-callout.css";

/** Waitlist card with a big button (text in content/waitlist.json → callout). Used on home and project. */
export function WaitlistCallout({ className = "" }: { className?: string }) {
  const { kicker, title, body, button, href } = waitlist.callout;
  return (
    <div className={`waitlist-callout ${className}`.trim()}>
      <div className="waitlist-callout__text">
        <p className="waitlist-callout__kicker">
          <span className="waitlist-callout__dot" aria-hidden="true" />
          {kicker}
        </p>
        <h2 className="waitlist-callout__title">{title}</h2>
        <p className="waitlist-callout__body">{body}</p>
      </div>
      <Link href={href} className="btn btn--primary btn--lg waitlist-callout__button">
        {button}
        <span aria-hidden="true" className="btn__chevron">›</span>
      </Link>
    </div>
  );
}
