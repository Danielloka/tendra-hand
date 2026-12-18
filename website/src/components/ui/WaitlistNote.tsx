import waitlist from "@content/waitlist.json";
import Link from "./Link";
import "./waitlist-note.css";

/** Small pill that points to /waitlist (text in content/waitlist.json → note). Used on home and project. */
export function WaitlistNote({ className = "" }: { className?: string }) {
  const { text, link, href } = waitlist.note;
  return (
    <Link href={href} className={`waitlist-note ${className}`.trim()}>
      <span className="waitlist-note__dot" aria-hidden="true" />
      <span className="waitlist-note__text">{text}</span>
      <span className="waitlist-note__link">
        {link}
        <span aria-hidden="true"> ›</span>
      </span>
    </Link>
  );
}
