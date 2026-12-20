# MeshCore packet v2

> **Status:** draft 0.3, 2026-12-19. Design only: no code, no test vectors, no review yet.
> Comments are welcome on anything; the open points are listed in section 27.
>
> **What changed since draft 0.2:** there is no handshake any more. Two nodes start talking at once, and their
> keys move forward inside the messages themselves (section 13), following nextgens' MeshCore-cryptosim
> proposal: epochs, a staggered ratchet with 3XDH, the next one-time keys spread over the messages with a
> fountain code, and synthetic-IV encryption. The post-quantum part is now MIKE, an isogeny key exchange mixed
> into every second epoch beside X25519 (section 19), instead of ML-KEM. The kinds `HS1` and `HS2` are gone.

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

**In short:** everything a node acts on is authenticated, replays fail by design, keys keep moving forward while
two nodes talk, no packet is spent on it, and the code stays small.

1. **Every packet a node acts on is authenticated**, by a 64-bit *tag* or a signature, and every byte that
   decides how it is handled (kind, route, scope, length, inner type) is covered. The only exceptions are the
   diagnostics: trace and discovery (sections 9 and 10), whose results never feed a decision.
2. **Replays fail by construction**: every message has its own key from its *epoch* and its number, a window
   refuses repeats, old epoch keys are deleted, and every answer is bound to its question.
3. **Forward secrecy and healing after a compromise** for everything between two nodes: while they talk, their
   keys move to a new epoch built from fresh one-time keys of both sides, and the old keys are deleted. Where
   both ends support it, a post-quantum exchange is mixed in as well (section 19).
4. **No extra packets for security.** There is no handshake: the next one-time keys travel in a few bytes of
   every message. The first message to a contact goes out at once.
5. **Little metadata in clear.** Who talks to whom shows only as a 2-byte *pair id* that changes with every
   epoch. What a message is (text, request, CLI, path) is inside the encryption.
6. **Relays need no keys and no state beyond today's**: a duplicate table, the path rules, the scope. No packet
   can make a relay transmit more than twice.
7. **Small code.** One data format for everything between two nodes, two one-shot formats (anonymous request,
   channel post), one cipher family. No compatibility machinery.

**Non-goals:** authenticating the path against relays (impossible: relays share no key with the endpoints,
section 23), hiding packet length, hiding that a node transmits.

## 3. v2 at a glance

**In short:** one small envelope that relays understand, eight kinds of packet inside it, and no handshake:
keys move forward inside the messages themselves.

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

### The eight kinds

| Kind | What it is for | Size of body |
|---|---|---|
| `ADVERT` | a node announces itself (signed) | 100 + data |
| `DATA` | everything between two nodes: texts, requests, logins, CLI, room posts | content + 16 |
| `ACK` | "message received", only the two ends can make it | 8 |
| `ANON`, `ANON_RE` | a question to a server without logging in, and its answer; also a first introduction | content + 41, + 16 |
| `GROUP` | a channel post | content + 18 |
| `TRACE` | a link probe that collects SNR per hop | 5 + route |
| `CONTROL` | "neighbours, please introduce yourselves" | 1 |

### Who does what

- **Relays** check the checksum, drop duplicates, apply the hop limit and the region scope, and forward. They
  never decrypt anything and hold no keys (Part B).
- **Endpoints** (companions, room servers, repeaters when you talk to them) keep a small *pair state* per
  contact. Each message has its own key; each message also carries 2 bytes of the sender's next one-time key.
  Once both sides hold the other's next key, they move to a new epoch with fresh keys (Part C).
- **Channels** keep today's model, a shared key; every post carries an 8-byte tag, a timestamp and a nonce
  against replays, and can optionally be signed by its sender (section 18).
- **Version 1 stays.** A node talks v2 to contacts that have shown they speak it, and v1 to everyone else
  (section 24).

## 4. A message from Alice to Bob, step by step

**In short:** Alice learns Bob's key from his advert and sends at once; the first answer tells her the route;
after a few messages each way, the pair moves to a fresh epoch without any extra packet.

```
 Alice                                              Bob
   |                                                  |
   | <-------------- ADVERT (signed) ---------------- |  1. Bob's key, name and role
   |                                                  |
   | --------------- DATA: TEXT, epoch 0, n = 0 ----> |  2. keys from both identities; by flood
   | <-------------- DATA: PATH, epoch 0, n = 0 ----- |  3. "your route to me" + the ACK
   |                                                  |
   | --------------- DATA: TEXT, epoch 0, n = 1 ----> |  4. direct; 2 bytes of Alice's next key ride along
   | <-------------- ACK (8 bytes) ------------------ |
   |                 ... messages both ways ...       |
   | --------------- DATA: TEXT, epoch 1, n = 0 ----> |  5. both next keys known: a fresh epoch
```

1. Bob's advert is signed over every byte, so Alice knows the key really is Bob's (section 12).
2. Alice and Bob each derive the same *epoch 0* keys from their two identity keys, with no packet exchanged.
   Alice sends her first message at once, by flood because she has no route yet (section 13.2).
3. A message that came by flood is answered with a `PATH` packet that carries both the route and the
   acknowledgement (section 15).
4. Every message carries 2 bytes of its sender's next one-time key, coded so that any 16 received messages are
   enough to rebuild it, whichever were lost (13.4).
5. Once Alice holds Bob's next key and has seen that Bob holds hers, she moves to epoch 1: its keys come from
   three fresh Diffie-Hellman values, and the keys of epoch 0 are deleted (13.5). Bob follows when her first
   epoch 1 message opens. From then on, a key stolen later no longer opens what was sent before.

## 5. Terms used in this document

| Term | Meaning |
|---|---|
| node | any MeshCore device |
| relay | a node forwarding a packet that is not addressed to it |
| endpoint | a node that sends or receives a packet's content |
| flood, direct | sent to everyone (each relay repeats once), or along a known path of relays |
| path | the list of relay hashes in the envelope; relays write it |
| region, scope | a named area of the mesh; a scoped flood is only repeated by relays of that region |
| advert | a signed packet in which a node announces its key, name and role |
| pair state | the keys and counters two endpoints keep for each other; on flash |
| epoch | one generation of a pair's keys; the pair moves to the next while it talks |
| candidate | a node's next one-time key, sent piece by piece inside its messages |
| ratchet | the step to a new epoch; old keys are deleted |
| pair id | 2 bytes that tell a receiver which pair a `DATA` packet belongs to; new every epoch |
| inner type | the first byte inside an encrypted `DATA` packet: text, request, login, ... |
| tag | the 8-byte authentication code that proves a packet was made by a key holder and not changed |
| nonce | a value that must never repeat under the same key |
| hint | a 1-byte prefix of a public key, used only to skip packets that are not yours |
| forward secrecy | a key stolen later does not open messages recorded earlier |
| post-compromise security | after a key is stolen, the pair heals once fresh keys have been exchanged |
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
| 1 | `DATA` | `pid2 ‖ ad ‖ C ‖ T8` | content + 16 (+ 18 in a post-quantum round) | 13 |
| 2 | `ACK` | `ack8` | 8 | 15 |
| 3 | `ANON` | `hint(R) ‖ E ‖ C ‖ T8` | content + 41 | 17 |
| 4 | `ANON_RE` | `rid4 ‖ r4 ‖ C ‖ T8` | content + 16 | 17 |
| 5 | `GROUP` | `chan2 ‖ ts4 ‖ r4 ‖ C ‖ T8` | content + 18 | 18 |
| 6 | `TRACE` | `tag4 ‖ flags ‖ route` | 5 + route | 9 |
| 7 | `CONTROL` | `want` | 1 | 10 |
| 8..15 | reserved | dropped | | |

There is no separate request, response, path return, login or CLI packet: each is an *inner type* of `DATA`
(section 14). An observer sees that two nodes exchange packets, not what they are.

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

**In short:** one cipher family (Ascon) for encryption, key derivation and random numbers, the curve keys
MeshCore already uses, and MIKE for the post-quantum part.

| Notation | Meaning |
|---|---|
| `a ‖ b` | concatenation |
| `x[i:j]` | bytes `i` up to but not including `j` |
| `LE16(n)`, `LE32(n)` | `n` as 2 or 4 bytes, little-endian |
| `ts4`, `r4`, `T8`, ... | the digit is the length in bytes |
| `KDF(label, x1, x2, ...; n)` | Ascon-CXOF128 (NIST SP 800-232) with customization string `"mcv2/" ‖ label`, over the inputs each prefixed by its length as one byte; output `n` bytes |
| `SIV(k, ad, p)` | encryption with a synthetic IV: `T8 = KDF("siv", k, ad, p; 8)`, `C = p ⊕ KDF("stream", k, T8; len(p))`; returns `C ‖ T8`. Opening recomputes `T8` from the decrypted `p` and compares |
| `X25519`, Ed25519 | as MeshCore uses them (vendored Monocypher) |
| `MIKE.keygen`, `MIKE.dh` | the MIKE key exchange, level I parameters (section 19) |
| `S_X` | node X's Ed25519 public key (its identity) |
| `A_X`, `a_X` | the Montgomery form of `S_X`, and X's X25519 scalar (the first 32 bytes of its expanded private key) |
| `hint(X)` | `S_X[0:1]`: a 1-byte lookup hint, never authentication |
| `generate(n)` | `n` bytes from the node's generator: an Ascon sponge whose state is kept across reboots and mixed at every ratchet (13.5) |

Rules that apply everywhere:

- Every key given to `SIV` is meant for one plaintext only. If a key is ever used twice (a counter lost in a
  reboot), `SIV` reveals only whether the two plaintexts were equal, nothing else.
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
| 3 | `PQ`: takes part in post-quantum rounds (section 19) |
| 7..4 | reserved, 0 |

| Field type | Value |
|---|---|
| 1 `NAME` | UTF-8, at most 32 bytes |
| 2 `POS` | latitude `LE32`, longitude `LE32`, signed, in 10^-6 degrees |
| others | reserved; a receiver skips a field whose type it does not know |

## 13. Conversations between two nodes

The design of this section follows nextgens' MeshCore-cryptosim proposal (`CRYPTO.md`, `RATIONALE.md`); where
this draft adds to it or departs from it, the text says so.

### 13.1 Overview

**In short:** no handshake. Two nodes start from keys their identities give them, and while they talk, each
message carries a little of the sender's next one-time key. When both sides hold the other's, they *ratchet*
to a new epoch with fresh keys, and delete the old ones.

| Property | Where it comes from |
|---|---|
| No extra packets | the next one-time keys travel in 2 bytes of every `DATA`, fountain-coded (13.4) |
| Works on lossy links | any 16 received messages rebuild a 32-byte key, whichever were lost |
| Authentication | the 8-byte tag on every message, and both identities mixed into every new epoch (3XDH, 13.5) |
| Forward secrecy | an epoch's keys are deleted after the next ratchet; a key stolen later opens nothing before it |
| Healing after a compromise | every ratchet mixes fresh one-time keys from both sides; a thief who stole the state loses the conversation once one ratchet passes without them |
| Replay protection | one key per message from its epoch and number, a window per epoch (13.3) |

Forward secrecy is *eventual*: it moves with the conversation, not with the clock. A pair that exchanges a few
messages moves to a new epoch; a pair that stays silent keeps its keys until it talks again. Messages of
epoch 0 rely on the identity keys alone (13.2, and section 27).

### 13.2 Pair state

**In short:** each node keeps, per contact, about 250 bytes of keys and counters on flash; epoch 0 comes from
the two identity keys, so the first message needs no exchange.

| Field | Bytes | Meaning |
|---|---|---|
| `RK` | 32 | the epoch's root key |
| `CKr_prev` | 32 | the receive chain of the previous epoch, for late packets |
| `c`, `C` | 32, 32 | own current one-time key pair |
| `c'`, `C'` | 32, 32 | own candidate (the next one-time key pair) |
| `C_peer` | 32 | the peer's current one-time public key |
| `C'_peer` | 32 | the peer's candidate, once decoded |
| `epoch` | 1 | the current epoch number |
| `n_send` | 2 | own message number in this epoch |
| windows | 2 × 4 | receive windows of the current and previous epoch (13.3) |
| flags | 1 | `PEER_CAND` (peer's candidate decoded), `PEER_ACKED` (peer has decoded ours) |

A pair in a post-quantum round adds its MIKE keys (section 19). The state is written to flash at every ratchet
and as 13.7 says for the counters. The decoder of 13.4 is kept in RAM, only for pairs that are mid-round.

**Epoch 0.** For a pair `X`, `Y` whose identity keys sort as `S_lo < S_hi` (as byte strings):

```
RK_0 = KDF("boot", X25519(a_X, A_Y), S_lo, S_hi; 32)
```

Both sides start with `c = a_X` and `C_peer = A_Y` (the identity keys stand in as the first one-time keys) and
generate a first candidate. The chain of the node with `S_lo` is `KDF("ck.lo", RK_0; 32)`, the other's
`KDF("ck.hi", RK_0; 32)`. Epoch 0 happens once per pair.

### 13.3 Data

**In short:** each message names its pair by a 2-byte id, carries its epoch and number, two bytes of the next
key and a tag; its key comes from the epoch's chain and its number.

```
k_n   = KDF("msg", CK_s, LE16(n); 32)         key of message n under the sender's chain CK_s
pid   = KDF("pid", CK_s; 2)                   the sender's pair id for this epoch

ad    = fe ‖ LE16(n) ‖ hint ‖ fec
body  = pid2 ‖ ad ‖ SIV(k_n, H ‖ pid2 ‖ ad, inner)
ack8  = KDF("ack", k_n; 8)                    the acknowledgement for message n
```

| Field | Bytes | Meaning |
|---|---|---|
| `pid2` | 2 | which pair this is, for the receiver; changes every epoch |
| `fe` | 1 | bits 3..0 the epoch, bits 7..4 flags |
| `n` | 2 | the sender's message number in this epoch, from 0 |
| `hint` | 1 | the first byte of the sender's candidate `C'` (identifies the round, 13.4) |
| `fec` | 2, or 4 with `WIDE` | one or two coded symbols of the candidate (13.4) |

| `fe` flag | Meaning |
|---|---|
| bit 4 `ACKC` | "I have decoded your candidate for this epoch" |
| bit 5 `WIDE` | `fec` is 4 bytes: the candidate carries a MIKE key (section 19) |
| bits 7..6 | reserved, 0 |

Epoch numbers: `0` is epoch 0 only; `1` to `14` are the active epochs, and the one after `14` is `1`; `15` is
never sent. `pid2` is our addition to the cryptosim format (which does not address pairs).

The receiver:

1. finds the pair whose expected `pid` for the current, previous or next epoch matches (13.6); `pid` is a
   lookup only, and a collision just means one more tag to check;
2. derives `k_n` and opens the `SIV`; on failure drops the packet and changes nothing;
3. refuses `n` below the epoch's window of `N_WIN` numbers or already marked in it, then marks it;
4. only then takes in the `fec` symbols and the `ACKC` flag (13.4, 13.5).

The chain key stays for the whole epoch and each `k_n` is derived from it directly, so lost or reordered
packets need no stored keys. The chain is deleted at the ratchet after next (13.5).

### 13.4 The next key, a little in every message

**In short:** the sender's candidate is cut into 16 symbols of 2 bytes; each message carries one, coded so that
any 16 messages that arrive give the whole key back.

- The candidate block is `C'` (32 bytes, `K = 16` symbols), or `C' ‖ M'` (112 bytes, `K = 56` symbols) in a
  post-quantum round (section 19), where `WIDE` sends two symbols per message.
- Message `n` carries equation `m = n`, or `m = 2n` and `2n + 1` with `WIDE`. Equation `m` is either a source
  symbol (row `m` of the identity) or a recovery symbol, a combination of all `K` symbols in GF(2^8) (polynomial
  `0x11B`) with coefficients `KDF("fec", hint, epoch, LE16(m); K)`.
- Order: equations `0` to `FEC_HEAD - 1` are source symbols, the next `FEC_MID` are recovery symbols, then the
  remaining source symbols, then recovery symbols for every later `m`. A link without loss decodes after `K`
  messages; a lossy one a few later.
- The receiver collects equations only from packets whose tag verified, for one round `(hint, epoch)` at a
  time, at most `FEC_MAX`. Once it holds `K` independent ones it solves them (Gaussian elimination), checks that
  `hint` is the first byte of the result, sets `PEER_CAND`, and from then on sends `ACKC`.
- A node draws its candidate again until its first byte differs from the previous candidate's, so two rounds
  never share a `hint`.

### 13.5 Ratchet

**In short:** the first side that holds the peer's next key and knows the peer holds its own moves to the next
epoch; the other follows when the first message of that epoch opens. Both sides contribute fresh keys to every
step.

**When.** A node ratchets first, before its next message, when `PEER_CAND` is set (it decoded the peer's
candidate) and `PEER_ACKED` is set (an authenticated packet of the current epoch from the peer carried `ACKC`).
The peer ratchets second, when a packet of the next epoch opens.

**How.** Both sides compute the same values (for `X` with candidate `c'_X`, and the peer `Y`):

```
dh1 = X25519(c'_X, C'_Y)                     candidate x candidate
dh2 = X25519(c'_X, A_Y)                      own candidate x peer identity
dh3 = X25519(a_X, C'_Y)                      own identity x peer candidate
IKM = dh1 ‖ min(dh2, dh3) ‖ max(dh2, dh3)    the pair is sorted as byte strings, so both sides agree
      [‖ mk]                                 in a post-quantum round: mk = MIKE.dh(m'_X, M'_Y), section 19
RK' = KDF("ratchet", RK, IKM; 32)
```

The chain of the side that ratcheted first is `KDF("ck.first", RK'; 32)`, the other's `KDF("ck.second", RK'; 32)`.
`dh2` and `dh3` tie both identities into every epoch (3XDH), so each ratchet authenticates the pair again; `dh1`
gives the fresh secret that forward secrecy and healing come from.

**First side**, on its next send:
1. keeps its current receive chain as `CKr_prev`, and sets `RK = RK'`;
2. its own candidate becomes its current key pair, and the peer's decoded candidate becomes `C_peer`;
3. draws a new candidate, wipes the old private keys, `epoch = epoch + 1`, `n_send = 0`, clears the round and
   both flags;
4. writes the pair state to flash, then sends under the new epoch.

**Second side**, on a packet whose `pid` and `epoch` are those of the next epoch:
1. if `PEER_CAND` is not set, drops it (it cannot derive the keys yet);
2. opens it with the next epoch's keys; on failure changes nothing;
3. on success, commits the same steps as the first side, with the chains the other way round.

**Precomputed.** A node computes `IKM` and `RK'` as soon as it decodes the peer's candidate, in the background,
and keeps them in RAM until the ratchet. A packet of the next epoch then costs one `KDF` to try, so a forged one
costs nothing more than any other, even in a post-quantum round where `mk` takes seconds (section 19).

**Generator.** At each ratchet a node also mixes `KDF("mix", RK', c'_X; 32)` into its random generator: the
peer's fresh key, through Diffie-Hellman, adds entropy that the peer cannot steer, and own `c'_X` keeps it
unknown to the peer.

### 13.6 Which keys open a packet

| Packet epoch | Keys | Note |
|---|---|---|
| current | current receive chain | |
| previous | `CKr_prev` | late packets of the last epoch |
| next | the precomputed next epoch (13.5) | needs `PEER_CAND`; commits the ratchet on success |
| any other | none | dropped |

### 13.7 Reboots and lost state

**In short:** the pair state survives a reboot; what happens to the counters and to a node that lost its state
entirely is partly still open.

- **Send counter.** A node writes `n_send + N_SAVE` to flash whenever `n_send` reaches the last value written,
  and after a reboot continues from the written value. A message number therefore never repeats under one key,
  and `SIV` keeps even a repeat harmless.
- **Receive window.** The window is written with the pair state. After a reboot of the receiver, a message of
  the current epoch recorded before the reboot and newer than the written window opens once more. Closing this
  is an open point (section 27).
- **Lost state.** A node that restores its identity without its pair states cannot talk to its old contacts:
  epoch 0 happens once per pair. Starting epoch 0 again on request would let an attacker force a pair back to
  identity-only keys, so a reset needs a user action on both sides. The exact procedure is an open point.

## 14. Inner types

**In short:** the first byte inside every `DATA` packet says what it is. Onlookers cannot tell a text from a
login or a CLI command.

| Inner type | Content | Answered by |
|---|---|---|
| `TEXT` | timestamp, flags, text (at most 162 bytes) | `ACK` |
| `REQ` | request id, request type, data | `RESP` |
| `RESP` | request id, data | |
| `PATH` | the path the answered message came by, its `ack8` | |
| `LOGIN1`, `LOGIN2`, `LOGIN3` | password exchange, section 16 | |
| `CLI`, `CLI_RE` | command, reply | |
| `POST` | room post | `ACK` |

A request id is the request's epoch and `n`. A response carries it inside the encryption, so it can answer only
that request, of that pair.

## 15. Acknowledgements and routes

**In short:** a direct message is acknowledged by an 8-byte code only the two ends can compute; a flooded one by a
sealed packet carrying the route and the acknowledgement together.

- A message that arrives direct is acknowledged with `ACK` (`ack8`), direct along the stored path. Only the two
  ends of the pair can compute `ack8`, and it differs for every message.
- A message that arrives by flood is answered with `DATA`/`PATH`, by flood. It carries the route the message
  came by (from the envelope's `path`) and the message's `ack8`. The sender learns the route and the
  acknowledgement in one packet, as MeshCore's path return with an ACK does today, but sealed.
- A retry is a new message (a new `n`), never the same bytes; a retry by flood is built anew.

## 16. Login

**In short:** logging in to a server proves the password without sending it, inside the pair's authenticated
messages.

Login runs inside the pair's `DATA`: the server is authenticated by its key, the client by its own. A client
the server does not know yet introduces itself first (section 17). The password is then proven with CPace, a
password-authenticated key exchange (IRTF CFRG draft `draft-irtf-cfrg-cpace`), carried as inner types `LOGIN1`
to `LOGIN3`; its exact encoding is an open point (section 27).

- The password never travels, in clear or encrypted, so a login in epoch 0 is as safe as any later one.
- A node that only pretends to be the server (another key, the same name) learns nothing from a login attempt
  but one online guess.
- A guest login without a password is the pair alone.
- Permissions belong to the pair state and end at logout, or when the server drops the pair.

## 17. Anonymous requests and introductions

**In short:** a read-only question to a server without revealing who asks; the same format lets a client
introduce itself to a server that has never seen its advert.

```
e = generate(32);  E = X25519(e, 9);  z = X25519(e, A_R)

ANON    = hint(R) ‖ E ‖ SIV(KDF("anon", z, E, S_R; 32), H ‖ hint(R) ‖ E, inner)
ANON_RE = rid4 ‖ r4 ‖ SIV(KDF("anon.re", z, E, rid, r4; 32), H ‖ rid ‖ r4, inner)
```

- `rid` is the first 4 bytes of the request's `T8`; `r4` is fresh random from the server. The asker keeps `z`
  for `T_ANS` to open the answer.
- A server answers only requests that read and change nothing. A replayed request costs one reply that nobody
  else can open.
- **Introduction.** The inner type `INTRO` carries `S_I ‖ data`, where `data` is the body of an epoch 0 `DATA`
  packet. The server learns the client's key, applies its policy (blocked keys, quota), creates the pair state
  in RAM and handles `data` as an ordinary `DATA`. It writes the pair state to flash only after a successful
  login. A client sends `INTRO` only to a server it has no epoch beyond 0 with; an `INTRO` for a pair the
  server already holds is handled as its `data` alone.
- A server answers at most `R_ALL` anonymous requests and introductions per minute, of which unknown keys may
  use at most half: known contacts are never crowded out.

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
body = chan2 ‖ ts4 ‖ r4 ‖ SIV(k, H ‖ chan2 ‖ ts4 ‖ r4, inner)
```

- `ts4` (the sender's clock, in seconds) and `r4` together make each post's key unique: two posts share a key
  only if they are sent in the same second with the same 4 random bytes. `ts` is in clear, so onlookers see the
  sender's clock.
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

## 19. Post-quantum rounds

**In short:** two nodes that both support it mix a MIKE key exchange into every second ratchet, beside X25519,
never instead of it. From the first such ratchet on, everything they send stays safe even against someone who
records it today and owns a quantum computer later.

MIKE is a post-quantum, non-interactive key exchange built on isogenies (ePrint 2026/2377; reference code
`tensor-mike/mike_c`, Apache-2.0). Like X25519, each side publishes a public key and both compute the same
shared secret from their own private key and the other's public key, so it fits the ratchet of 13.5 without
another message. This draft uses its level I parameters (`p308_633`): public key 80 bytes, private key 29 bytes.
ML-KEM, the post-quantum part of draft 0.2, is dropped: its keys and ciphertexts (about 1,100 bytes each) cost
too much airtime.

**Rounds.** When both adverts set `PQ`, the candidate a node draws on entering epoch `e` carries a MIKE key pair
`(m', M')` beside `c'` whenever `e + 1` is even. The candidate block is then `C' ‖ M'` (112 bytes, 56 symbols),
sent two symbols per message with `WIDE`: about 28 messages instead of 16. At the ratchet, `IKM` ends with
`mk = MIKE.dh(m'_X, M'_Y)`, the MIKE keys are promoted and wiped like the X25519 ones, and the round after is an
X25519 round again.

**Why alternate, and why never alone.** MIKE is young; the ratchet keeps X25519 in every step, so a break of
MIKE costs only the post-quantum property, never the classical one. Because `RK` carries forward, one
post-quantum round protects every later epoch until a quantum attacker could break one and also catch the round
after; alternating halves the cost while keeping that property. Authentication stays classical (3XDH): the rounds
protect against an attacker who records now, not one who is already active with a quantum computer.

**Cost, measured** (one level I shared secret; MIKE's field arithmetic in 32-bit words, written in assembly for
each chip; key pairs and shared secrets bit-identical to the reference code from a fixed seed):

| Chip | Key pair | Shared secret | Stack |
|---|---|---|---|
| nRF52840, 64 MHz | 0.30 s | 2.3 s | 27 KB |
| ESP32-S3, 240 MHz | 0.20 s | 1.55 s | 27 KB |

MIKE's code is at most about 56 KB on the nRF52840 and 76 KB on the ESP32-S3, plus 12 KB for SHAKE (sizes
before unused functions are removed). A node draws the MIKE key pair when it draws the candidate and computes
`mk` when it decodes the peer's candidate, both in the background (13.5), never while a packet waits. The pair
state grows by about 190 bytes during a round (`m'`, `M'`, `M'_peer`).

**Constant time.** The field routines (multiplication, squaring, addition, subtraction, negation) are assembly
on both chips: no branch and no memory address depends on the values, carries come from the carry flag
(Cortex-M4) or from set-if-less-than (Xtensa), and the reduction below `p` is done with masks. Over 36 input
pairs (zero, one, values next to `p`, tiny and random ones) each routine took the same number of cycles every
time: on the nRF52840 a multiplication 388 and an addition 110, on the ESP32-S3 (fastest run per pair) 1,348
and 135. The compilers turned some carries of the C version into branches, so the assembly is part of the
implementation, not only a speed-up.

**Hardware engines do not help.** Sending the field multiplications to the nRF52840's CryptoCell (CC310) or the
ESP32-S3's RSA accelerator was measured and was slower than the software (8.8 s on the CC310; 2.3 s on the RSA
accelerator against 1.55 s), because each 318-bit operation plus moving the operands costs more than the
multiplication itself.

---

# Part D: Reference

## 20. Replay protection by kind

| Kind | Mechanism | After a reboot of the receiver |
|---|---|---|
| `ADVERT` | signed `ts`, strictly increasing per key | stored as today |
| `DATA` | one key per epoch and `n`, window of `N_WIN` per epoch, keys of older epochs deleted | window restored from flash; see 13.7 |
| `ACK` | keyed on the message | nothing pending: ignored |
| `ANON` | none needed: read-only; an `INTRO` for a known pair is only its `DATA` | as before |
| `ANON_RE` | bound to the request by `rid`, `z` kept `T_ANS` | dropped |
| `GROUP` | clock window and nonce list (`ts4 ‖ r4`) | a replay within `T_GRP` is shown once more |
| `TRACE` | duplicate table per leg | a replayed trace runs once more, at most two sends per relay |
| `CONTROL` | answers at most once per `T_DISC` | answered once more |

## 21. Parameters

Starting values, to be tuned with the reference model and a simulation of the fountain code. "Flood RTT" is the
round-trip flood timeout MeshCore computes from the LoRa preset today.

| Name | Meaning | Value |
|---|---|---|
| `N_WIN` | receive window per epoch, in message numbers | 16 |
| `N_SAVE` | send counter reserved per flash write | 16 |
| `FEC_HEAD`, `FEC_MID` | source symbols sent first, recovery symbols after them | 10, 4 |
| `FEC_MAX` | equations kept per round | 64 (128 with `WIDE`) |
| `R_ALL` | anonymous answers and introductions per minute, in all (unknown keys at most half) | 12 |
| `T_ANS` | how long an anonymous asker waits | flood RTT |
| `T_GRP` | channel clock window | ±10 min |
| `N_GRP` | channel nonces remembered | 64 |
| `T_DISC`, `T_DISC_J` | discovery answer interval, random delay | 60 s, 2 s |

## 22. Sizes compared with version 1

Overhead is every byte of a packet except the text itself. Version 1 pads its encryption to 16-byte blocks, so
its overhead varies with the text length; v2 does not pad.

| | Version 1 | v2 | Difference |
|---|---|---|---|
| Channel post | 8 + padding (0 to 15) | 19 | −4 to +11 |
| Direct message | 9 + padding (0 to 15) | 22 (24 in a post-quantum round) | −2 to +13 |
| ACK | 4 | 8 | +4 |
| Advert with name and position | 100 + data | 100 + data + 4 (field labels) | +4 |
| Path, per hop | 1 (default) | 2 | +1 |
| Scope, one region | 4 | 2 | −2 |
| Checksum, every packet | none | 2 | +2 |
| Key exchange | none | none: 2 bytes of every message (4 in a post-quantum round) | |
| First contact with a server that does not know the client | anonymous login request | `INTRO`: 73 bytes more than a `DATA`, once | |
| Longest text: message, channel post | 160, 160 | 162, 165 | +2, +5 |

Channel texts include the sender's name, as today ("Name: text").

## 23. Security notes

- **Path.** Relays write it and share no key with the endpoints, so nobody can authenticate it: a relay can
  claim a route it is not on. 2-byte path hashes make that harder to aim; route choice is the defence.
- **Relay amplification.** A relay cannot check end-to-end tags, so it forwards a forged or modified packet
  once, like any other new packet. That costs the attacker what sending its own packets costs. A trace is
  bounded to two sends per relay (section 9), discovery to one answer per `T_DISC` (section 10).
- **Hints and pair ids.** `hint(R)` in `ANON` points to about one node in 256, and never to the caller.
  `pid2` links the packets of one sender in one epoch; it changes at every ratchet and is derived from keys an
  onlooker does not hold.
- **Epoch 0.** Its keys come from the two identity keys alone: someone who later steals either identity key
  can open the messages sent before the first ratchet. Every later epoch is protected (section 27).
- **Tag length.** 8 bytes, as the cryptosim proposal: a forgery succeeds with probability 2^-64 per try, and
  every epoch re-authenticates both identities by 3XDH.
- **Clock.** Only channel freshness depends on the clock.
- **Post-quantum.** Covered by section 19 for pairs that both support it, from their first post-quantum round
  on; channels, adverts and epoch 0 are classical.

## 24. Coexistence with version 1

**In short:** v2 is used with a contact once that contact has proven it speaks v2; everyone else gets version 1
as today. There is no fallback.

A node that speaks v2 keeps its version 1 stack as it is, and sends both its v1 advert (unchanged) and its v2
advert. A contact counts as v2 once a v2 packet authenticated as from it has arrived: its v2 advert, or a `DATA`
that opened under its key. That also proves a v2 route exists. From then on the node sends that contact only v2
and never falls back to version 1; a message that cannot be delivered over v2 fails. Contacts that never sent v2
get version 1 as today. Channels follow their mode instead (18.3).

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
- login, CLI, requests and channel posts use the existing commands; the firmware runs the ratchet, the login
  exchange and the post-quantum rounds itself.

New optional frames expose what is new: setting a channel's mode first, later the pair's epoch, post-quantum
status and verified channel senders. An app that does not know them ignores them.

## 27. Open points

- **Epoch 0.** Messages before the first ratchet (about 16 each way) rely on the identity keys only. One option:
  the first message to a new contact carries the whole candidate (32 bytes more, once), so the pair ratchets
  after one round trip.
- **Replays after a receiver reboot** within the current epoch (13.7).
- **Per-pair cost.** About 250 bytes of flash and RAM per contact (about 440 in a post-quantum round), and one
  flash write per ratchet per contact: wear and RAM on a companion with hundreds of contacts.
- **Lost pair state.** How two users reset a pair without opening a downgrade (13.7).
- **Counter wrap.** A one-way link never ratchets (no `ACKC` comes back); what a sender does when `n` reaches
  65,535.
- **Pair ids.** `pid2` is this draft's addition; whether relays or receivers need a packet identifier as well
  (the cryptosim discussion suggests one), given that the duplicate hash already covers the whole body.
- **Fountain code.** GF(2^8) or GF(2), and the order of source and recovery symbols, to be settled by
  simulation.
- **MIKE.** Level I or level III (`p474_593`: public key 122 bytes, about three times the time per shared
  secret); a post-quantum round every second epoch, or less often; a dedicated squaring routine (about 0.1 s
  less on the nRF52840); review of the assembly by someone other than its author.
- **Signalling v2 to version 1 contacts.** This draft uses the v2 advert. The cryptosim proposal signals inside
  version 1 messages instead; current receivers accept only one non-zero byte after a text's terminator (the
  extended attempt byte, values 4 to 254), so such a signal would have to use that byte.
- The exact CPace encoding for login (section 16).
- Advert field types beyond `NAME` and `POS`, and how today's advert extras map to them.
- The parameter values, from the reference model and a bench run.
- The exact frames of section 26.
