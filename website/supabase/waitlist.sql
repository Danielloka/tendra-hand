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

-- ---- Phone alerts (migrations waitlist_ntfy_notify + waitlist_ntfy_budget_labels, 2026-12-18) ----------------
-- Each NEW sign-up sends a push via ntfy.sh to a secret topic. The topic is generated in the database and kept in
-- Supabase Vault (name 'ntfy_waitlist_topic'); it is never in code or this repo. The alert carries only the answers
-- (role, interest, price range, country, source): never the email or the note. Errors never block a sign-up.
-- Read the topic: select decrypted_secret from vault.decrypted_secrets where name = 'ntfy_waitlist_topic';
create extension if not exists pg_net with schema extensions;

do $$
begin
  if not exists (select 1 from vault.secrets where name = 'ntfy_waitlist_topic') then
    perform vault.create_secret('tendra-waitlist-' || replace(gen_random_uuid()::text, '-', ''), 'ntfy_waitlist_topic',
                                'ntfy.sh topic for waitlist sign-up alerts');
  end if;
end $$;

create or replace function private.notify_waitlist_signup()
returns trigger
language plpgsql
security definer
set search_path = ''
as $$
declare
  topic text;
  total bigint;
begin
  select decrypted_secret into topic from vault.decrypted_secrets where name = 'ntfy_waitlist_topic';
  if topic is null then
    return new;
  end if;
  select count(*) into total from private.waitlist;
  perform net.http_post(
    url := 'https://ntfy.sh',
    body := jsonb_build_object(
      'topic', topic,
      'title', 'New Tendra waitlist sign-up (#' || total || ')',
      'message', concat_ws(' · ',
        case new.role when 'lab' then 'Research lab' when 'company' then 'Company' when 'hobbyist' then 'Maker'
                      when 'education' then 'Education' else 'Other' end,
        case new.interest when 'kit' then 'wants a kit' when 'assembled' then 'wants a ready-built hand'
                          else 'following along' end,
        case new.budget when 'under_500' then 'under $500' when '500_1500' then '$500–1,500'
                        when '1500_3000' then '$1,500–3,000' when '3000_6000' then '$3,000–6,000'
                        when 'over_6000' then 'over $6,000' when 'unsure' then 'price unsure' end,
        new.country,
        'via ' || coalesce(new.source, 'website')),
      'tags', jsonb_build_array('raised_hand'),
      'click', 'https://supabase.com/dashboard/project/huxihhgidbeemlbhkfrt/explorer/notebook/17716612-6112-40be-a6d0-1c89c93dabdb'
    ),
    headers := '{"Content-Type": "application/json"}'::jsonb
  );
  return new;
exception when others then
  return new;  -- an alert problem must never block a sign-up
end;
$$;
revoke all on function private.notify_waitlist_signup() from public, anon, authenticated;

drop trigger if exists waitlist_notify on private.waitlist;
create trigger waitlist_notify
  after insert on private.waitlist
  for each row execute function private.notify_waitlist_signup();

-- ---- Email confirmation (double opt-in) + housekeeping (2026-12-19) ------------------------------------------
-- Phase 1, migration waitlist_double_optin (additive: the live site keeps working on join_waitlist meanwhile).
-- The website now calls these functions from its server with the Supabase SECRET key (env SUPABASE_SECRET_KEY,
-- never in the browser), so they are granted to service_role only. The confirmation token is random, emailed to
-- the address by the website (Resend), and only its SHA-256 hash is stored; anon can no longer add sign-ups
-- directly (phase 2), so nobody can confirm an address they don't own.
alter table private.waitlist
  add column if not exists confirmed_at       timestamptz,
  add column if not exists confirm_token_hash text,
  add column if not exists confirm_sent_at    timestamptz,
  add column if not exists confirm_sends      smallint not null default 0;
create unique index if not exists waitlist_confirm_token_key
  on private.waitlist (confirm_token_hash) where confirm_token_hash is not null;
create index if not exists waitlist_confirm_sent_at_idx on private.waitlist (confirm_sent_at);
-- Sign-ups from the old form (before double opt-in) ticked the consent box but never got a confirmation email:
-- count them as confirmed, so housekeeping never deletes them (security review 2026-12-19).
update private.waitlist set confirmed_at = created_at where confirmed_at is null and confirm_sends = 0;

-- Sign up (or re-sign up while unconfirmed). Returns a fresh plain token when a confirmation email should be sent,
-- or null when none should (already confirmed, or an email went out less than 10 minutes ago, or 5 already sent).
-- The website answers "ok" either way, so the form can't be used to check who is on the list.
create or replace function public.waitlist_signup(
  p_email text, p_role text, p_interest text, p_budget text default null,
  p_country text default null, p_note text default null, p_source text default null,
  p_consent boolean default false
) returns text
language plpgsql
security definer
set search_path = ''
as $$
declare
  v_token text;
  v_row   private.waitlist%rowtype;
begin
  if p_email is null or char_length(p_email) > 254
     or p_email !~* '^[^@\s]+@[^@\s]+\.[^@\s]+$' then
    raise exception 'invalid email' using errcode = '22023';
  end if;
  if not coalesce(p_consent, false) then
    raise exception 'consent required' using errcode = '22023';
  end if;
  -- Botnet safety nets (per-IP limit = Vercel Firewall rule on /api/waitlist):
  -- 300 new rows per 10 minutes, and about 90 confirmation emails per day (Resend's free plan sends 100 a day;
  -- summing confirm_sends over rows sent to in the last day over-counts resends, which errs on the safe side).
  if (select count(*) from private.waitlist where created_at > now() - interval '10 minutes') >= 300
     or (select coalesce(sum(confirm_sends), 0) from private.waitlist
          where confirm_sent_at > now() - interval '1 day') >= 90 then
    raise exception 'too many sign-ups right now' using errcode = 'PT429';
  end if;

  insert into private.waitlist (email, role, interest, budget, country, note, source, consent)
  values (trim(p_email), p_role, p_interest, nullif(p_budget, ''),
          nullif(trim(p_country), ''), nullif(trim(p_note), ''), nullif(p_source, ''), true)
  on conflict (lower(email)) do update
     set role = excluded.role, interest = excluded.interest, budget = excluded.budget,
         country = excluded.country, note = excluded.note, source = excluded.source
   where waitlist.confirmed_at is null;  -- until confirmed, the latest answers count (a stranger's can't stick)

  select * into v_row from private.waitlist where lower(email) = lower(trim(p_email)) for update;
  if v_row.confirmed_at is not null
     or v_row.confirm_sends >= 5
     or v_row.confirm_sent_at > now() - interval '10 minutes' then
    return null;
  end if;

  -- 2 × 122 random bits from gen_random_uuid (core Postgres, no extension needed).
  v_token := replace(gen_random_uuid()::text, '-', '') || replace(gen_random_uuid()::text, '-', '');
  update private.waitlist
     set confirm_token_hash = encode(sha256(convert_to(v_token, 'UTF8')), 'hex'),
         confirm_sent_at    = now(),
         confirm_sends      = confirm_sends + 1
   where id = v_row.id;
  return v_token;
end;
$$;

-- Confirm from the emailed link. True if the token belongs to a sign-up (also when it was already confirmed),
-- false if it is unknown or older than 7 days.
create or replace function public.waitlist_confirm(p_token text)
returns boolean
language plpgsql
security definer
set search_path = ''
as $$
begin
  if p_token is null or p_token !~ '^[0-9a-f]{64}$' then
    return false;
  end if;
  update private.waitlist
     set confirmed_at = coalesce(confirmed_at, now())
   where confirm_token_hash = encode(sha256(convert_to(p_token, 'UTF8')), 'hex')
     and (confirmed_at is not null or confirm_sent_at > now() - interval '7 days');
  return found;
end;
$$;

-- Run twice a week by the Vercel cron job /api/cron/waitlist. It keeps the free Supabase project from pausing
-- (it pauses after 7 days without API requests), and deletes sign-ups never confirmed within 14 days.
create or replace function public.waitlist_housekeeping()
returns integer
language plpgsql
security definer
set search_path = ''
as $$
declare
  n integer;
begin
  delete from private.waitlist
   where confirmed_at is null
     and coalesce(confirm_sent_at, created_at) < now() - interval '14 days';
  get diagnostics n = row_count;
  return n;
end;
$$;

revoke all on function public.waitlist_signup(text,text,text,text,text,text,text,boolean) from public, anon, authenticated;
revoke all on function public.waitlist_confirm(text) from public, anon, authenticated;
revoke all on function public.waitlist_housekeeping() from public, anon, authenticated;
grant execute on function public.waitlist_signup(text,text,text,text,text,text,text,boolean) to service_role;
grant execute on function public.waitlist_confirm(text) to service_role;
grant execute on function public.waitlist_housekeeping() to service_role;

-- Phase 2, migration waitlist_double_optin_cutover (after the new website is live):
-- the old anon entry point goes away, and the phone alert fires when someone CONFIRMS instead of on every insert.
-- Rows the old form added between phase 1 and phase 2 count as confirmed too (done before the new trigger exists).
update private.waitlist set confirmed_at = created_at where confirmed_at is null and confirm_sends = 0;
drop function if exists public.join_waitlist(text,text,text,text,text,text,text,boolean);

create or replace function private.notify_waitlist_signup()
returns trigger
language plpgsql
security definer
set search_path = ''
as $$
declare
  topic text;
  total bigint;
begin
  select decrypted_secret into topic from vault.decrypted_secrets where name = 'ntfy_waitlist_topic';
  if topic is null then
    return new;
  end if;
  select count(*) into total from private.waitlist where confirmed_at is not null;
  perform net.http_post(
    url := 'https://ntfy.sh',
    body := jsonb_build_object(
      'topic', topic,
      'title', 'New confirmed Tendra waitlist sign-up (#' || total || ')',
      'message', concat_ws(' · ',
        case new.role when 'lab' then 'Research lab' when 'company' then 'Company' when 'hobbyist' then 'Maker'
                      when 'education' then 'Education' else 'Other' end,
        case new.interest when 'kit' then 'wants a kit' when 'assembled' then 'wants a ready-built hand'
                          else 'following along' end,
        case new.budget when 'under_500' then 'under $500' when '500_1500' then '$500–1,500'
                        when '1500_3000' then '$1,500–3,000' when '3000_6000' then '$3,000–6,000'
                        when 'over_6000' then 'over $6,000' when 'unsure' then 'price unsure' end,
        new.country,
        'via ' || coalesce(new.source, 'website')),
      'tags', jsonb_build_array('raised_hand'),
      'click', 'https://supabase.com/dashboard/project/huxihhgidbeemlbhkfrt/explorer/notebook/17716612-6112-40be-a6d0-1c89c93dabdb'
    ),
    headers := '{"Content-Type": "application/json"}'::jsonb
  );
  return new;
exception when others then
  return new;  -- an alert problem must never block a sign-up
end;
$$;
revoke all on function private.notify_waitlist_signup() from public, anon, authenticated;

drop trigger if exists waitlist_notify on private.waitlist;
create trigger waitlist_notify
  after update of confirmed_at on private.waitlist
  for each row
  when (old.confirmed_at is null and new.confirmed_at is not null)
  execute function private.notify_waitlist_signup();
