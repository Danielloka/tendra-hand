-- Waitlist schema for the Supabase project "tendra-hand" (applied 2026-12-18 as migration create_waitlist).
-- The table lives in a schema the API doesn't expose; the website can only insert through join_waitlist().
create schema if not exists private;
revoke all on schema private from public, anon, authenticated;

create table private.waitlist (
  id          bigint generated always as identity primary key,
  email       text not null,
  role        text not null check (role in ('lab','company','hobbyist','education','other')),
  interest    text not null check (interest in ('kit','assembled','following')),
  budget      text check (budget in ('under_500','500_1500','1500_3000','3000_6000','over_6000','unsure')),
  country     text check (char_length(country) <= 80),
  note        text check (char_length(note) <= 1000),
  source      text check (char_length(source) <= 80),
  consent     boolean not null check (consent),
  created_at  timestamptz not null default now()
);
create unique index waitlist_email_key on private.waitlist (lower(email));
create index waitlist_created_at_idx on private.waitlist (created_at);  -- for the rate cap (migration waitlist_rate_cap, 2026-12-18)
alter table private.waitlist enable row level security;

create or replace function public.join_waitlist(
  p_email text, p_role text, p_interest text, p_budget text default null,
  p_country text default null, p_note text default null, p_source text default null,
  p_consent boolean default false
) returns void
language plpgsql
security definer
set search_path = ''
as $$
begin
  if p_email is null or char_length(p_email) > 254
     or p_email !~* '^[^@\s]+@[^@\s]+\.[^@\s]+$' then
    raise exception 'invalid email' using errcode = '22023';
  end if;
  if not coalesce(p_consent, false) then
    raise exception 'consent required' using errcode = '22023';
  end if;
  -- Global safety cap against botnet floods: 300 new sign-ups per 10 minutes (migration waitlist_rate_cap).
  -- The per-IP limit is the Vercel Firewall rule (3 per 10 min), so one visitor can never trip this for everyone.
  -- PT429 makes the Data API answer HTTP 429; the website shows "busy, try again in a few minutes".
  if (select count(*) from private.waitlist where created_at > now() - interval '10 minutes') >= 300 then
    raise exception 'too many sign-ups right now' using errcode = 'PT429';
  end if;
  insert into private.waitlist (email, role, interest, budget, country, note, source, consent)
  values (trim(p_email), p_role, p_interest, nullif(p_budget, ''),
          nullif(trim(p_country), ''), nullif(trim(p_note), ''), nullif(p_source, ''), true)
  on conflict (lower(email)) do nothing;  -- same answer for repeat sign-ups: no leak
end;
$$;

revoke all on function public.join_waitlist(text,text,text,text,text,text,text,boolean) from public, authenticated;
grant execute on function public.join_waitlist(text,text,text,text,text,text,text,boolean) to anon;
