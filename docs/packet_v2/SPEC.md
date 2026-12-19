# MeshCore packet v2

> **Status:** draft 0.2, 2026-12-19. Design only: no code, no test vectors, no review yet.
> Comments are welcome on anything; the open points are listed in section 27.

## How to read this document

| If you are... | Read | Time |
|---|---|---|
| curious what v2 is | Part A (sections 1 to 5) | 15 minutes |
| writing relay (repeater) code | Part A, then Part B (6 to 10) | 1 hour |
| writing endpoint code (companion, server) | everything, Part C (11 to 19) in detail | an afternoon |
| reviewing the security | Part A, Part C, then sections 20 and 23 | an afternoon |

Every section starts with **In short**, one or two plain sentences. The rest of the section is the exact rule.
Formulas are in boxes; the text around them says what they do. Words in *italics* on first use are explained in
section 5.

---

# Part A: Overview

## 1. What packet v2 is

**In short:** a new, separate packet format for MeshCore, designed from scratch for security, that runs on the
same radios and the same mesh as today's packets.

MeshCore's packet header already reserves a version number for a future format (`PAYLOAD_VER_2` in
`src/Packet.h`, header bits 7..6 = `01`). Packet v2 uses it. Today's packets (version 1) and the code that
handles them stay exactly as they are: nothing in this document reads, changes or depends on them. A node that
speaks both keeps two separate stacks side by side (section 24).

## 2. Goals and non-goals

**In short:** everything a node acts on is authenticated, replays fail by design, conversations stay secret
even if a key leaks later, and the code stays small.

1. **Every packet a node acts on is authenticated**, by a 64-bit *tag* or a signature, and every byte that
   decides how it is handled (kind, route, scope, length, inner type) is covered. The only exceptions are the
   diagnostics: trace and discovery (sections 9 and 10), whose results never feed a decision.
2. **Replays fail by construction**: *sessions* live only in RAM, messages are
   numbered with a window, and every answer is bound to its question.
3. **Forward secrecy** for everything between two nodes: messages, requests, CLI, logins. Where both ends
   support it, a post-quantum secret is mixed in as well (section 19).
4. **Little metadata in clear.** Who talks to whom shows only in handshakes, and only as a 1-byte *hint*. What a
   message is (text, request, CLI, path) is inside the encryption.
5. **Relays need no keys and no state beyond today's**: a duplicate table, the path rules, the scope. No packet
   can make a relay transmit more than twice.
6. **Small code.** One handshake for every pair of nodes, one data format for everything inside a session, and
   two one-shot formats (anonymous request, channel post). No compatibility machinery.

**Non-goals:** authenticating the path against relays (impossible: relays share no key with the endpoints,
section 23), hiding packet length, hiding that a node transmits.

## 3. v2 at a glance

**In short:** one small envelope that relays understand, ten kinds of packet inside it, and one handshake that
every pair of nodes uses before they talk.

### What a packet looks like on the air

```
+-----+-------+------+--------+------------------+-----+
| hdr | scope | plen |  path  |       body       | chk |
|  1  | 0..9  |  1   | 0..64  |    up to 184     |  2  |   bytes
+-----+-------+------+--------+------------------+-----+
  |       |       |      |            |              `-- checksum that relays verify
  |       |       |      |            `-- the packet's content (encrypted or signed)
  |       |       |      `-- relay hashes, written by relays as today
  |       |       `-- number of hops and hash size
  |       `-- region code(s), only on scoped floods
  `-- version, kind, route
```

The largest packet is 254 bytes, inside LoRa's 255. Section 6 has every field.

### The ten kinds

| Kind | What it is for | Size of body |
|---|---|---|
| `ADVERT` | a node announces itself (signed) | 100 + data |
| `HS1`, `HS2` | the two halves of the handshake that opens a session | 81, 44 |
| `DATA` | everything inside a session: texts, requests, logins, CLI, room posts | content + 14 |
| `ACK` | "message received", only the two ends can make it | 8 |
| `ANON`, `ANON_RE` | a question to a server without logging in, and its answer | content + 41, + 16 |
| `GROUP` | a channel post | content + 18 |
| `TRACE` | a link probe that collects SNR per hop | 5 + route |
| `CONTROL` | "neighbours, please introduce yourselves" | 1 |

### Who does what

- **Relays** check the checksum, drop duplicates, apply the hop limit and the region scope, and forward. They
  never decrypt anything and hold no keys (Part B).
- **Endpoints** (companions, room servers, repeaters when you talk to them) open a *session* with a two-packet
  handshake, then exchange numbered, encrypted `DATA` packets. Each message has its own key, deleted after use
  (Part C).
- **Channels** keep today's model, a shared key; every post carries an 8-byte tag, a timestamp and a nonce
  against replays, and can optionally be signed by its sender (section 18).
- **Version 1 stays.** A node talks v2 to contacts that have shown they speak it, and v1 to everyone else
  (section 24).

## 4. A message from Alice to Bob, step by step

**In short:** Alice learns Bob's key from his advert, opens a session with one round trip, then sends numbered
encrypted messages; the first answer also tells her the route.

```
 Alice                                              Bob
   |                                                  |
   | <-------------- ADVERT (signed) ---------------- |  1. Bob's key, name and role
   |                                                  |
   | --------------- HS1 (81 bytes) ----------------> |  2. "let's talk"; Alice's identity
   |                                                  |     is inside, encrypted to Bob
   | <-------------- HS2 (44 bytes) ----------------- |  3. both now hold the session keys
   |                                                  |
   | --------------- DATA: TEXT, n = 0 -------------> |  4. sent by flood: no route yet
   | <-------------- DATA: PATH --------------------- |  5. "your route to me" + the ACK
   |                                                  |
   | --------------- DATA: TEXT, n = 1 -------------> |  6. sent direct along that route
   | <-------------- ACK (8 bytes) ------------------ |  7. only Bob could have made it
```

1. Bob's advert is signed over every byte, so Alice knows the key really is Bob's (section 12).
2. Alice sends handshake 1. It names Bob only by a 1-byte hint; Alice's own key is encrypted, so onlookers do
   not learn who is calling (section 13.2).
3. Bob answers with handshake 2. Now both derive the same session keys, one chain per direction (13.3). A
   copy of handshake 1 replayed later gets nowhere: only Alice can finish it (13.5).
4. Each message gets a number `n` and its own key; the key is deleted once used (13.4).
5. A message that came by flood is answered with a `PATH` packet that carries both the route and the
   acknowledgement, sealed in the session (section 15).
6. and 7. From then on messages go direct and are acknowledged with an 8-byte `ACK`.

The first message to a contact waits for one handshake round trip. The session then stays open until a reboot,
1,000 messages or 24 hours, and is renewed in the background (13.6).

## 5. Terms used in this document

| Term | Meaning |
|---|---|
| node | any MeshCore device |
| relay | a node forwarding a packet that is not addressed to it |
| endpoint | a node that sends or receives a packet's content |
| initiator, responder | the endpoint that starts a handshake (`I`), and the one it calls (`R`) |
| flood, direct | sent to everyone (each relay repeats once), or along a known path of relays |
| path | the list of relay hashes in the envelope; relays write it |
| region, scope | a named area of the mesh; a scoped flood is only repeated by relays of that region |
| advert | a signed packet in which a node announces its key, name and role |
| session | the shared keys two endpoints hold after a handshake; kept in RAM only |
| inner type | the first byte inside an encrypted `DATA` packet: text, request, login, ... |
| tag | the 8-byte authentication code that proves a packet was made by a key holder and not changed |
| nonce | a value that must never repeat under the same key |
| hint | a 1-byte prefix of a public key, used only to skip packets that are not yours |
| forward secrecy | a key stolen later does not open messages recorded earlier |
| replay | an old packet recorded and sent again |
| duplicate table | the list relays keep of packets they have already forwarded |

---

# Part B: On the air (what every relay implements)

## 6. Envelope

**In short:** the bytes every node can read: a header byte, an optional region scope, the path, the body and a
checksum.

```
hdr(1) ‖ [scope] ‖ plen(1) ‖ path(plen bytes) ‖ body ‖ chk(2)
```

### 6.1 Header byte

```
  bit   7   6   5   4   3   2   1   0
      +-------+---------------+-------+
      |  0 1  |     kind      | route |
      +-------+---------------+-------+
      version      (4 bits)    (2 bits)
```

| Route | Meaning | Scope field |
|---|---|---|
| `0` | scoped flood, one region | one 2-byte code |
| `1` | flood | none |
| `2` | direct | none |
| `3` | scoped flood, two to four regions | a count `c` (2 to 4), then `c` codes: `1 + 2c` bytes |

Kinds are listed in section 6.4.

### 6.2 The other fields

- **`scope`**: the region code(s), section 8. Relays never change it.
- **`plen`**: bits 5..0 are the hop count, bits 7..6 the hash size minus one. A path with hops uses hashes of
  **2 to 4 bytes**; a 1-byte hash is dropped (except in `TRACE`, section 9). The path is at most 64 bytes, so at
  most 32 hops with 2-byte hashes.
- **`path`**: the only field a relay changes.
- **`body`**: the kind's content (6.4).
- **`chk`**: CRC-16/ARC (polynomial `0x8005`, deliberately not the radio's `0x1021`) over
  `hdr ‖ scope ‖ plen ‖ path ‖ body`. It catches every error of up to three flipped bits at this length, so a
  copy the radio damaged without noticing is dropped instead of being relayed as a new packet.

`hdr ‖ scope` is called **`H`** in the rest of the document. Every tag and signature covers `H` and the whole
body, so kind, route and scope cannot be changed without the packet failing at its receiver.

### 6.3 Sizes

- `scope ‖ body` is at most 186 bytes. That is 184 bytes of body with one region or none, 2 bytes fewer for
  each further region and 1 for the count. Text limits in this document assume one region or none.
- The largest packet is 1 + 186 + 1 + 64 + 2 = 254 bytes (header, scope and body, `plen`, path, `chk`), inside
  LoRa's 255.

### 6.4 Kinds

| Kind | Name | Body | Length | Section |
|---|---|---|---|---|
| 0 | `ADVERT` | `S ‖ ts4 ‖ sig64 ‖ data` | 100 + data (data at most 84) | 12 |
| 1 | `HS1` | `hint(R) ‖ E_I ‖ Cs ‖ Ts8 ‖ T8` | 81 | 13.2 |
| 2 | `HS2` | `rid4 ‖ E_R ‖ T8` | 44 | 13.3 |
| 3 | `DATA` | `sid4 ‖ n2 ‖ C ‖ T8` | content + 14 | 13.4 |
| 4 | `ACK` | `ack8` | 8 | 15 |
| 5 | `ANON` | `hint(R) ‖ E ‖ C ‖ T8` | content + 41 | 17 |
| 6 | `ANON_RE` | `rid4 ‖ r4 ‖ C ‖ T8` | content + 16 | 17 |
| 7 | `GROUP` | `chan2 ‖ ts4 ‖ r4 ‖ C ‖ T8` | content + 18 | 18 |
| 8 | `TRACE` | `tag4 ‖ flags ‖ route` | 5 + route | 9 |
| 9 | `CONTROL` | `want` | 1 | 10 |
| 10..15 | reserved | dropped | | |

There is no separate request, response, path return, login or CLI packet: each is an *inner type* of `DATA`
(section 14). An observer sees that two sessions exchange packets, not what they are.

## 7. Relay rules

**In short:** check, de-duplicate, forward as MeshCore does today. A relay never needs to understand a body,
except adverts, traces and discovery.

A relay handles each received v2 packet in this order:

1. **Drop** it if any of these holds: unknown kind; bad `chk`; a 1-byte path hash; a route-3 count outside 2 to
   4; a region code `0x0000` or `0xFFFF`; `scope ‖ body` longer than 186 bytes. The `chk` check comes before the
   duplicate check, so a damaged copy is neither delivered nor relayed as new.
2. **Duplicates:** look the packet up in the existing duplicate table by
   ```
   dup = KDF("dup", H with the route bits cleared, body; 8)
   ```
   The path is left out, so the same packet arriving by two routes is one packet. (`TRACE` adds its leg,
   section 9.)
3. **Forward** as MeshCore does today: flood and direct forwarding, the hop limit, and the region rules of
   section 8. A relay that writes the path recomputes `chk`.

`ADVERT`, `TRACE` and `CONTROL` are also processed as a node does (sections 9, 10, 12).

## 8. Region scope

**In short:** a scoped flood carries a 2-byte code per region; a relay repeats it only if it belongs to one of
those regions. A packet may name up to four regions.

A region is a 16-byte region key, as in MeshCore today (a hashtag region's key comes from its name). The code of
a packet for a region is

```
code = KDF("scope", region_key, hdr with the route bits cleared, body; 2)
```

read as a little-endian number; `0x0000` becomes `0x0001` and `0xFFFF` becomes `0xFFFE`, so neither is ever
sent. The code depends on the kind and the body, so it cannot be moved to another packet. Anyone who holds the
region key can compute it, so it filters floods and authenticates nothing.

- **Sending.** A node floods scoped with route `0` and the code of one region, or with route `3` and the codes of
  two to four regions, in the order it chooses.
- **Forwarding.** A relay computes the packet's code for each region it holds that allows floods, once per
  packet, and forwards the flood if any of its codes is listed. Otherwise it does not forward it, as MeshCore
  does today with one code. A packet therefore floods the union of its regions; to get from one listed region to
  another, the two must touch.
- **Replies.** A reply to a scoped packet is flooded with the codes of those listed regions whose keys the
  replier holds (it finds them by the same comparison); if it holds none of them, with its default region. A
  reply to an unscoped flood is unscoped.
- The scope is part of `H`, so the endpoints' tag covers it: a relay that strips or changes a code only stops
  the packet being delivered, like any other change. The limit of four regions keeps a list from being used to
  go around relays that limit unscoped floods.

## 9. Trace

**In short:** a link probe that goes out along a route of relays and comes back the same way, each relay adding
the SNR it heard. No relay forwards one trace more than twice, so it can never loop.

```
body  = tag4 ‖ flags ‖ route
route = r_0 ‖ r_1 ‖ ... ‖ r_(L-1)          (the outbound relays; L at most 32)
```

- `tag4` is random from the sender, which recognises its trace on return by it.
- `flags` bits 1..0 are the route's hash size minus one (at least 2 bytes); bits 7..2 reserved, 0.
- The trace is sent direct. Its `path` holds one SNR byte per hop (`plen` bits 7..6 = 0); its hop count `i` is
  the number of SNR bytes so far.

```
 sender -> r_0 -> r_1 -> ... -> r_(L-1) -> r_(L-2) -> ... -> r_0 -> sender
           \_________ leg 0 __________/   \____________ leg 1 ____________/
 i:         0      1          L-1           L                    2L-2    2L-1
```

A node that receives a trace with `i < 2L - 1`:

1. expects the hop `r_i` if `i < L` (leg 0, outbound), or `r_(2L-2-i)` otherwise (leg 1, the way back);
2. if its own hash is the one expected, looks the trace up in the duplicate table by
   `KDF("dup", H with the route bits cleared, body, leg; 8)`;
3. if it is new: marks it, appends its SNR, recomputes `chk` and forwards it. Otherwise it drops it.

At `i = 2L - 1` the trace is back, and the sender matches `tag4`.

A relay listed twice on one leg forwards only the first time, so the trace dies there: it can neither loop nor
make the same relays answer each other. One trace costs at most `2L - 1` transmissions, at most two per relay,
the same as a message out and its reply back along that route. Nothing in a trace is authenticated: its SNR
values are a diagnostic and never feed route choice.

## 10. Discovery

**In short:** "neighbours, please introduce yourselves"; they answer with their normal signed advert.

`CONTROL` is sent direct with an empty path and is never forwarded. Its one-byte body `want` has bit `r` set for
each role `r` (section 12) the sender is looking for. A node of such a role answers with its `ADVERT`, sent
direct with an empty path, after a random delay of up to `T_DISC_J`, and at most once per `T_DISC` however many
requests arrive. The answer is signed like any advert, so nothing new is needed to trust it.

---

# Part C: Between endpoints

## 11. Notation and primitives

**In short:** one cipher family (Ascon) for encryption and key derivation, and the curve keys MeshCore already
uses.

| Notation | Meaning |
|---|---|
| `a ‖ b` | concatenation |
| `x[i:j]` | bytes `i` up to but not including `j` |
| `LE16(n)`, `LE32(n)` | `n` as 2 or 4 bytes, little-endian |
| `ts4`, `r4`, `T8`, ... | the digit is the length in bytes |
| `AEAD(k, ad, p)` | Ascon-AEAD128 (NIST SP 800-232) with key `k[0:16]` and nonce `k[16:32]`, over associated data `ad` and plaintext `p`; returns `C ‖ T8`, the ciphertext and the first 8 bytes of the tag |
| `KDF(label, x1, x2, ...; n)` | Ascon-CXOF128 with customization string `"mcv2/" ‖ label`, over the inputs each prefixed by its length as one byte; output `n` bytes |
| `X25519`, Ed25519 | as MeshCore uses them (vendored Monocypher) |
| `S_X` | node X's Ed25519 public key (its identity) |
| `A_X`, `a_X` | the Montgomery form of `S_X`, and X's X25519 scalar (the first 32 bytes of its expanded private key) |
| `hint(X)` | `S_X[0:1]`: a 1-byte lookup hint, never authentication |
| `generate(n)` | `n` bytes from the node's random generator (DRBG) |

Rules that apply everywhere:

- Every key `k` given to `AEAD` is used for one plaintext only, so the nonce taken from it never repeats.
- Every X25519 result is compared with `0^32`; on a match the operation is abandoned silently.
- Time values marked "flood RTT" in section 21 come from the LoRa preset, as MeshCore computes its timeouts.

## 12. Adverts

**In short:** a node's signed self-introduction. The signature covers the whole packet, and fields are labelled
so new ones can be added later.

```
body = S ‖ ts4 ‖ sig64 ‖ data
sig  = Ed25519.sign(a_S, H ‖ S ‖ ts4 ‖ data)
```

The signature covers the header and the whole body: a byte appended, removed or changed fails it, and so does a
changed kind or scope. A receiver accepts an advert only if the signature verifies and `ts` is greater than the
last accepted `ts` for `S`. A node signs each advert it sends anew, with the current `ts`.

`data` is one flags byte, then fields written as `type(1) ‖ len(1) ‖ value`:

| Flags bits | Meaning |
|---|---|
| 1..0 | role: 0 companion, 1 repeater, 2 room server, 3 sensor |
| 2 | `FWD`: forwards v2 packets |
| 3 | `PQ`: takes part in the post-quantum exchange (section 19) |
| 7..4 | reserved, 0 |

| Field type | Value |
|---|---|
| 1 `NAME` | UTF-8, at most 32 bytes |
| 2 `POS` | latitude `LE32`, longitude `LE32`, signed, in 10^-6 degrees |
| others | reserved; a receiver skips a field whose type it does not know |

## 13. Sessions

### 13.1 Overview

**In short:** before two nodes talk, they run one handshake (two packets). It authenticates both, agrees fresh
keys, and works the same for companion to companion and client to server.

The handshake follows the Noise IK pattern (from the Noise Protocol Framework): the initiator already knows the
responder's key, from its advert; the responder learns the initiator's key from the handshake itself, so a
server needs no prior entry for a client.

Three Diffie-Hellman values are combined, each with its own job:

| Value | Between | Proves / gives |
|---|---|---|
| `es` | I's one-time key and R's identity | only R can read handshake 1 |
| `ss` | both identities | both ends are who they claim |
| `ee`, `se` | R's one-time key with I's one-time key and identity | fresh keys every session (forward secrecy) |

When the pair holds a post-quantum value `pq` (section 19), `ss` below means
`ss = KDF("pq.ss", X25519(a_I, A_R), pq; 32)`; otherwise `ss = X25519(a_I, A_R)`.

### 13.2 Handshake 1 (I to R)

**In short:** I sends a one-time public key and its own identity, encrypted so only R can read it.

```
e_I = generate(32);  E_I = X25519(e_I, 9)          one-time key pair
es  = X25519(e_I, A_R)
ks  = KDF("hs1.s", es, E_I, S_R; 32)
Cs ‖ Ts8 = AEAD(ks, H ‖ hint(R) ‖ E_I, S_I)        I's identity, encrypted
k1  = KDF("hs1", es, ss, E_I, S_I, S_R; 32)
T8  = AEAD(k1, H ‖ hint(R) ‖ E_I ‖ Cs ‖ Ts8, "")   proves I holds its private key

send  hint(R) ‖ E_I ‖ Cs ‖ Ts8 ‖ T8                81 bytes
```

R, for an `HS1` whose hint is its own:

1. computes `es` and opens `Cs`; on failure, drops it;
2. checks `S_I`: a small-order key, a blocked key, or a key its policy refuses means drop. Policy for unknown
   keys: a server accepts them within its quota (section 21); a companion accepts its contacts, and unknown keys
   only if its user allows it;
3. computes `ss` and verifies `T8`; on failure, drops it. (When R holds more than one `pq` value for `S_I`, it
   tries them as section 19.2 says.)
4. answers with handshake 2, within the limits of 13.5.

### 13.3 Handshake 2 (R to I)

**In short:** R sends its own one-time key; now both derive the session keys. The answer is bound to that exact
handshake 1.

```
e_R = generate(32);  E_R = X25519(e_R, 9)
ee  = X25519(e_R, E_I);  se = X25519(e_R, A_I)
m   = KDF("master", es, ss, ee, se, E_I, E_R, S_I, S_R; 32)
rid = first 4 bytes of the T8 of handshake 1
T8' = AEAD(KDF("hs2", m; 32), H ‖ rid ‖ E_R, "")

send  rid ‖ E_R ‖ T8'                               44 bytes
```

I finds its outstanding handshake by `rid`; a handshake 2 for anything else does not exist for it.

From `m` both derive, for each direction (`i2r` and `r2i`):

- the chain key `KDF("chain.<dir>", m; 32)`,
- the session id `sid = KDF("sid.<dir>", m; 4)`.

`e_I`, `e_R`, `es`, `ee`, `se` and `m` are wiped once the chain keys exist.

I switches to the new session when handshake 2 verifies. R keeps the new session beside its current one and
switches when the first `DATA` under it opens. A session is never written to flash: a reboot ends it, and every
packet recorded under it can never be opened again.

### 13.4 Data

**In short:** each message carries the session id and a message number; its key comes from a chain that only
moves forward, and is deleted after use.

```
k_n       = KDF("msg", chain_n; 32)            key of message n
chain_n+1 = KDF("step", chain_n; 32)           the chain moves on

send  sid4 ‖ LE16(n) ‖ AEAD(k_n, H ‖ sid4 ‖ LE16(n), inner)
ack8  = KDF("ack", k_n; 8)                      the acknowledgement for message n
```

- `n` counts the sender's messages in this session, from 0. It is the explicit nonce. A session is renewed long
  before `n` would wrap (13.6).
- The receiver finds the session by `sid` and derives `k_n` by stepping its chain, at most `N_SKIP` steps ahead.
- Keys of skipped messages (lost, or arriving out of order) go to one pool shared by all sessions: `N_KEEP` keys,
  each dropped when used or after `T_SKIP`, the oldest first when the pool is full.
- A 64-message window refuses a value of `n` below it, or one already marked.
- A chain key and a message key are wiped as soon as they are used: forward secrecy per message.

### 13.5 Replayed and flooded handshakes

**In short:** a replayed handshake 1 costs one useless answer and can never complete; answers are rate-limited
per key and in total.

A recorded handshake 1 verifies again, and nothing needs to stop it. R answers it with a fresh `E_R`. The
session that answer would start stays pending (the newest `N_PEND` per initiator, for `T_PEND`), and nobody can
complete it, because only the holder of the original `e_I` can derive `m`. R's current session changes only when
a `DATA` opens under a new one. No counter, no clock, nothing on flash.

An attacker can also make a new key for every handshake. So R answers at most `R_HS` handshakes per `T_HS` for
one initiator key, and at most `R_ALL` per minute in all, of which unknown keys may use at most half: known
contacts are never crowded out.

### 13.6 Lifetime

**In short:** sessions renew themselves in the background.

A session is renewed by a new handshake after `M_MAX` messages in either direction or after `T_MAX`, only when
there is traffic, make-before-break (the old session works until the new one does). It is dropped after
`2 M_MAX` messages or `2 T_MAX`. A node may renew on command.

## 14. Inside a session: inner types

**In short:** the first byte inside every `DATA` packet says what it is. Onlookers cannot tell a text from a
login or a CLI command.

| Inner type | Content | Answered by |
|---|---|---|
| `TEXT` | timestamp, flags, text (at most 164 bytes) | `ACK` |
| `REQ` | request id, request type, data | `RESP` |
| `RESP` | request id, data | |
| `PATH` | the path the answered message came by, its `ack8` | |
| `LOGIN1`, `LOGIN2`, `LOGIN3` | password exchange, section 16 | |
| `CLI`, `CLI_RE` | command, reply | |
| `POST` | room post | `ACK` |
| `KEM` | post-quantum exchange segment, section 19.3 | `ACK` |

A request id is the request's `n`. A response carries it inside the encryption, so it can answer only that
request, in that session.

## 15. Acknowledgements and routes

**In short:** a direct message is acknowledged by an 8-byte code only the two ends can compute; a flooded one by a
sealed packet carrying the route and the acknowledgement together.

- A message that arrives direct is acknowledged with `ACK` (`ack8`), direct along the stored path. Only the two
  ends of the session can compute `ack8`, and it differs for every message.
- A message that arrives by flood is answered with `DATA`/`PATH`, by flood. It carries the route the message
  came by (from the envelope's `path`) and the message's `ack8`. The sender learns the route and the
  acknowledgement in one packet, as MeshCore's path return with an ACK does today, but sealed in the session.
- A retry is a new message (a new `n`), never the same bytes; a retry by flood is built anew.

## 16. Login

**In short:** logging in to a server proves the password without sending it, inside an already authenticated
session.

Login runs inside a session, after handshakes 1 and 2 with the server: the server is already authenticated by
its key, and the client by its own. The password is then proven with CPace, a password-authenticated key
exchange (IRTF CFRG draft `draft-irtf-cfrg-cpace`), carried as inner types `LOGIN1` to `LOGIN3`; its exact
encoding is an open point (section 27).

- The password never travels, in clear or encrypted.
- A node that only pretends to be the server (another key, the same name) learns nothing from a login attempt
  but one online guess.
- A guest login without a password is the session alone.
- Permissions belong to the session and end with it.

## 17. Anonymous requests

**In short:** a read-only question to a server (its regions, owner, clock) without opening a session or
revealing who asks.

```
e = generate(32);  E = X25519(e, 9);  z = X25519(e, A_R)

ANON    = hint(R) ‖ E ‖ AEAD(KDF("anon", z, E, S_R; 32), H ‖ hint(R) ‖ E, inner)
ANON_RE = rid4 ‖ r4 ‖ AEAD(KDF("anon.re", z, E, rid, r4; 32), H ‖ rid ‖ r4, inner)
```

- `rid` is the first 4 bytes of the request's `T8`; `r4` is fresh random from the server. The asker keeps `z`
  for `T_ANS` to open the answer.
- A server answers only requests that read and change nothing, within the unknown-key quota of 13.5. A replayed
  request costs one reply that nobody else can open.

## 18. Channels

**In short:** same channels and keys as today; every post has an 8-byte tag, a timestamp and a nonce, and can
be signed by its sender. Each channel has a mode that says which format to post in.

### 18.1 Posts

A channel is its key, as in version 1: the same `channel_key` serves both formats, and v2 derives its own keys
from it, so no channel is created or shared anew.

```
r4   = generate(4)
k    = KDF("group", channel_key, ts4, r4; 32)
chan2 = KDF("chan", channel_key; 2)
body = chan2 ‖ ts4 ‖ r4 ‖ AEAD(k, H ‖ chan2 ‖ ts4 ‖ r4, inner)
```

- `ts4` (the sender's clock, in seconds) and `r4` together are the nonce: two posts share a key only if they are
  sent in the same second with the same 4 random bytes. `ts` is in clear, so onlookers see the sender's clock.
- A receiver drops a post whose `ts` is more than `T_GRP` from its own clock, or whose `ts4 ‖ r4` is in its list
  of the last `N_GRP` nonces.
- `inner` starts with its type: `TEXT` (text, at most 165 bytes) or `TEXT_SIGNED`.

### 18.2 Signed posts

```
TEXT_SIGNED = text ‖ hint(S) ‖ Ed25519.sign(a_S, H ‖ chan2 ‖ ts4 ‖ r4 ‖ text)
```

A receiver verifies `TEXT_SIGNED` against the advert keys it holds whose hint matches, and shows the post as
from that contact, verified; without a match it shows it as unverified. A plain `TEXT` is unverified: anyone
with the channel key can post it under any name. Signing costs 65 bytes (text at most 100) and makes the post
provable to third parties; the sender chooses it per post.

### 18.3 Channel mode

Channel members are anonymous, so a node cannot learn whether all of them speak v2, and a channel cannot switch
by itself as a contact does (section 24). Each channel a node holds therefore has a mode, stored with the
channel:

| Mode | Posts are sent as | Posts shown |
|---|---|---|
| **v1** (default for every channel) | version 1, so v1 members see them | both formats |
| **v2** | v2 only | v2 only: version 1 posts are ignored |

v2 mode is meant for channels whose members all run v2, such as a private group. Only the user changes the mode.
An app may suggest v2 when it sees v2 posts on a channel in v1 mode; it never switches by itself. The mode
travels with the channel where channels are shared (a share link or QR code carries it), so new members join in
the same mode.

## 19. Post-quantum secret

**In short:** two nodes that both support it run a post-quantum key exchange (ML-KEM-768) inside their session
every 28 days, and mix the result into every later handshake. Traffic recorded today then stays safe even
against a future quantum computer.

Two nodes whose adverts both set `PQ` agree on a 32-byte secret `pq` per pair by an ML-KEM-768 exchange inside
their session, and mix it into `ss` (13.1). Someone who records the traffic now and breaks X25519 later gets
nothing keyed under `pq`. The exchange itself is authenticated only classically, by the session it runs in, so
it protects a pair only if it ran before such an attacker existed.

### 19.1 Exchange

Roles are fixed: the node whose `S` is smaller as a byte string is `P`, the other `Q`. `P` starts.

1. `P` takes a 64-byte seed, computes `(ek, dk) = ML-KEM-768.KeyGen_internal(seed[0:32], seed[32:64])`
   (FIPS 203) and sends `ek` (1,184 bytes) in segments (19.3).
2. `Q` assembles `ek`, takes 32 random bytes `x` and computes
   ```
   (K, ct) = ML-KEM-768.Encaps_internal(ek, x)
   pq_n    = KDF("pq.init", K, pq_old, S_P, S_Q, KDF("pq.hash", ek; 32), KDF("pq.hash", ct; 32); 32)
   conf8   = KDF("pq.confirm", pq_n; 8)
   ```
   with `pq_old` its current `pq` for `P`, or empty. It stores `pq_n` before it sends any part of `ct`, wipes
   `K`, `x` and `ek` (keeping its hash), and sends `ct` (1,088 bytes) in segments, then `conf8`.
3. `P` assembles `ct` and `conf8`, recomputes `dk` from the seed, `K = ML-KEM-768.Decaps(dk, ct)` and `pq_n`.
   On a `conf8` mismatch it abandons the exchange.
4. `P` stores `pq_n` as its current value, keeps the one before as *previous* until confirmed, wipes the seed,
   `dk`, `K` and `ct`, and starts a new handshake. `Q` switches to `pq_n` when a handshake verifies under it.

### 19.2 Values kept per contact (on flash)

The current `pq`; `t_pq`, when it was agreed; and during a switch one other value: *previous* on `P`, *new* on
`Q`. A handshake is verified under the current value, then the other one. Once a pair has confirmed a `pq`, a
handshake without one is never accepted: there is no downgrade.

### 19.3 Segments and timing

```
KEM segment = xid(1) ‖ part(1) ‖ first(1) ‖ count(1) ‖ data
```

| `part` | Meaning |
|---|---|
| 1 `EK` | units of `ek` (74 units in all) |
| 2 `CT` | units of `ct` (68 units in all) |
| 3 `CONF` | `conf8` |
| 4 `REQUEST` | from `Q`: please start an exchange |
| 5 `ABORT` | the exchange `xid` will not complete |

- `data` is `count` 16-byte units, starting at unit `first`. `ek` takes 8 packets, `ct` 7.
- A segment goes only to a contact with a direct path, at most one packet per `T_PQ_STEP`, and only when
  nothing else waits to be sent. A unit not acknowledged after `T_PQ_RESEND` is sent again.
- `P` starts when it holds no `pq` for the contact, after `T_PQ`, on `REQUEST`, or on its user's command. It
  abandons after `ABORT`, or after `T_PQ_STALL` without progress.

---

# Part D: Reference

## 20. Replay protection by kind

| Kind | Mechanism | After a reboot of the receiver |
|---|---|---|
| `ADVERT` | signed `ts`, strictly increasing per key | stored as today |
| `HS1` | none needed: cannot complete (13.5) | one useless `HS2` per replay, rate-limited |
| `HS2` | bound to an outstanding `HS1` by `rid` | nothing outstanding: dropped |
| `DATA` | session keys in RAM, window on `n` | session gone: never opens |
| `ACK` | keyed on the message | nothing pending: ignored |
| `ANON` | none needed: read-only | as before |
| `ANON_RE` | bound to the request by `rid`, `z` kept `T_ANS` | dropped |
| `GROUP` | clock window and nonce list (`ts4 ‖ r4`) | a replay within `T_GRP` is shown once more |
| `TRACE` | duplicate table per leg | a replayed trace runs once more, at most two sends per relay |
| `CONTROL` | answers at most once per `T_DISC` | answered once more |

## 21. Parameters

Starting values, to be tuned with the reference model. "Flood RTT" is the round-trip flood timeout MeshCore
computes from the LoRa preset today.

| Name | Meaning | Value |
|---|---|---|
| `N_SKIP` | furthest jump ahead of the expected `n` | 64 |
| `N_KEEP` | skipped-message keys kept, all sessions together | 32 |
| `T_SKIP` | how long a skipped key is kept | 4 × flood RTT |
| `M_MAX` | messages per direction before renewal | 1,000 |
| `T_MAX` | session age before renewal | 24 h |
| `N_PEND`, `T_PEND` | pending sessions kept per initiator, and for how long | 2, flood RTT |
| `R_HS`, `T_HS` | handshake answers per initiator key | 4 per minute |
| `R_ALL` | handshake and anonymous answers per minute, in all (unknown keys at most half) | 12 |
| `T_ANS` | how long an anonymous asker waits | flood RTT |
| `T_GRP` | channel clock window | ±10 min |
| `N_GRP` | channel nonces remembered | 64 |
| `T_DISC`, `T_DISC_J` | discovery answer interval, random delay | 60 s, 2 s |
| `T_PQ` | post-quantum renewal | 28 days |
| `T_PQ_STEP`, `T_PQ_RESEND`, `T_PQ_STALL` | segment pacing, resend, give up | 30 s, 5 min, 1 h |

## 22. Sizes compared with version 1

Overhead is every byte of a packet except the text itself. Version 1 pads its encryption to 16-byte blocks, so
its overhead varies with the text length; v2 does not pad.

| | Version 1 | v2 | Difference |
|---|---|---|---|
| Channel post | 8 + padding (0 to 15) | 19 | −4 to +11 |
| Direct message | 9 + padding (0 to 15) | 20 | −4 to +11 |
| ACK | 4 | 8 | +4 |
| Advert with name and position | 100 + data | 100 + data + 4 (field labels) | +4 |
| Path, per hop | 1 (default) | 2 | +1 |
| Scope, one region | 4 | 2 | −2 |
| Checksum, every packet | none | 2 | +2 |
| Session start | none | 81 + 44, once per session | new |
| Longest text: message, channel post | 160, 160 | 164, 165 | +4, +5 |

Channel texts include the sender's name, as today ("Name: text").

## 23. Security notes

- **Path.** Relays write it and share no key with the endpoints, so nobody can authenticate it: a relay can
  claim a route it is not on. 2-byte path hashes make that harder to aim; route choice is the defence.
- **Relay amplification.** A relay cannot check end-to-end tags, so it forwards a forged or modified packet
  once, like any other new packet. That costs the attacker what sending its own packets costs. A trace is
  bounded to two sends per relay (section 9), discovery to one answer per `T_DISC` (section 10).
- **Hints.** `hint(R)` in `HS1` and `ANON` points to about one node in 256, and never to the caller. `sid` links
  the packets of one session, not the session to a key.
- **Clock.** Only channel freshness depends on the clock.
- **Post-quantum.** Covered by section 19 for pairs that both support it; channels and adverts are classical.

## 24. Coexistence with version 1

**In short:** v2 is used with a contact once that contact has proven it speaks v2; everyone else gets version 1
as today. There is no fallback.

A node that speaks v2 keeps its version 1 stack as it is, and sends both its v1 advert (unchanged) and its v2
advert. A contact counts as v2 once a v2 packet authenticated as from it has arrived: its v2 advert, or a
handshake or data packet that opened under its key. That also proves a v2 route exists. From then on the node
sends that contact only v2 and never falls back to version 1; a message that cannot be delivered over v2 fails.
Contacts that never sent v2 get version 1 as today. Channels follow their mode instead (18.3).

## 25. Rollout

1. **Relays first.** MeshCore relays learn to forward v2 packets (Part B: envelope checks, route, hop limit,
   scope, duplicate table, trace and discovery rules) without reading the rest. Adverts and everything else stay
   as they are. This is a small change and harmless to everything else.

   The same change carries one fix to version 1: a relay does not forward a v1 `TRACE` whose route lists its own
   hash more than twice (`TRACE_MAX_VISITS`, `helpers/RoutingPolicy.h`). A round trip passes each relay twice
   and still works; a route that bounces between the same relays is not forwarded.
2. **Endpoints next.** Nodes speak v2 to each other; contacts switch as section 24 says, as routes that carry v2
   appear.

## 26. Companion protocol

**In short:** phone apps keep working unchanged; the firmware does the v2 work.

The firmware maps v2 onto today's frames:

- a contact record gets a "v2" flag (section 24), and a channel record its mode (18.3);
- the expected-ACK code shown to the app is `ack8[0:4]`;
- login, CLI, requests and channel posts use the existing commands; the firmware runs the session, the login
  exchange and the post-quantum exchange itself.

New optional frames expose what is new: setting a channel's mode first, later session state, post-quantum status
and verified channel senders. An app that does not know them ignores them.

## 27. Open points

- The exact CPace encoding for login (section 16).
- Advert field types beyond `NAME` and `POS`, and how today's advert extras map to them.
- The parameter values, from the reference model and a bench run.
- The exact frames of section 26.
