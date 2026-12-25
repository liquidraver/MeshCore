# MeshCore packet v2

> **Status:** draft 0.15, 2026-12-25. Tried over the air: the relay rules (Part B), adverts and links (12), texts between
> two companions with their ratchet, routes and acknowledgements (13 to 15, 24), introductions between companions (17),
> the MIKE ratchet beside the P-384 one, up to its second step (19), logins, requests and commands at repeaters, room
> servers and sensors, room posts, questions without a login (14 to 17), unsigned channel posts (18) and
> discovery (10). Design only: signed channel posts.
> Comments are welcome on anything; the open points are listed in section 27.
>
> **What changed since draft 0.14**, after the first messages on a live mesh (24):
> - *All tries of a message go out in one version.* Two unanswered direct tries used to turn the rest into version 1, and the chat
>   for a day. On a route of 6 to 9 hops the direct tries were lost in both versions; the floods that got through were version 1.
> - *A handshake after each text that version 1 delivered* finds the way back to v2, instead of a trial once a day.
>
> **What changed from draft 0.13 to 0.14**, found by implementing channels (18) and discovery (10):
> - *The mode of a channel is part of its name*: a name that ends in `-v2` means v2 mode. Every app can set it, and it travels in
>   today's share links and QR codes.
> - *A removed nonce closes its own second too.* Before, a post as old as the newest removed one could be replayed.
> - *One list of nonces for all channels* is enough, and a node whose clock is not set shows posts without the clock window.
> - *Said exactly now:* the numbers of the inner types, the length of the key in the KDF, and that a `TEXT` starts with the sender's name.
> - *An answer to `CONTROL` names the version 1 key*, by which today's apps know the node, and nothing but that and how it heard the question.
> - *Four answers in two minutes*, not one a minute: a second asker would have found nobody. The random delay is counted in airtimes.
> - *A question can say `since`*, as in version 1.
>
> **What changed from draft 0.12 to 0.13**, found by implementing logins at repeaters and room servers:
> - *The CPace encoding is there* (16): the map to the curve, what goes into the keys, and x-coordinates alone.
> - *One share for each password of the server.* An app has one field for the password and does not know whether it is the
>   admin's or the guests'; CPace needs to know which one is meant.
> - *The client proves first.* If the server did, every `LOGIN2` would tell a guesser whether the guess was right, without a
>   `LOGIN3` the server could count.
> - *`INTRO_RE` of a server brings the route*, and `LOGIN3` can travel in a `PATH`: a first login takes two floods, not four.
> - *The client proves its version 1 key as well* (16). Otherwise a person had two entries at a server, had to be given rights twice,
>   and the posts of a v2 member came from an author nobody's app knows.
> - *Nothing is sent twice by itself.* The first packet of a pair, a `LOGIN3` and every message go out once; the user or the app decides
>   whether to try again.
> - *Every login starts a new pair*, and a node may keep such pairs in RAM only (13.7, 17).
>
> **What changed from draft 0.11 to 0.12**, found by implementing the MIKE ratchet (19):
> - *Both sides say in every `DATA` that they take part* (`PQ`, bit 4 of `fe`). Before, only an advert told, and with the
>   setting `on` the advert with `MIKEH` was never sent, because `LINK` and `MIKEH` do not fit into one: the ratchet would
>   not have started. A pair made by an introduction had no advert at all.
> - *`MIKEH` is no longer needed.* The pieces of `I` travel in packets that both P-384 identities authenticate, which is as
>   strong as the signature of the advert. A `MIKEH` that was heard is still checked.
> - *After a reboot* a node calculates its own MIKE public key again even if its next step is ready: the peer still needs the
>   pieces.
>
> **What changed from draft 0.10 to 0.11**, found by implementing introductions between companions (17):
> - *An introduction to a companion carries the link to the version 1 key*, so it can come from a v2 key the other side does
>   not know, and one advert is enough for a pair.
> - *Each attempt has its own one-time key.* Draft 0.10 kept one over all attempts, but then the packets are identical and
>   relays drop the second as a duplicate.
> - *When both sides ask at once*, the request of the lower id counts. Otherwise each would take the pair of the other.
> - *A first packet, `NEW`*, starts a pair between companions, which have nothing else to send at that moment.
> - *Starting again needs no user with the setting `on`*, and both users with `enforce`.
>
> **What changed from draft 0.9 to 0.10**, from the first users' point of view:
> - *One setting with three values: `off`, `on`, `enforce`* (24). With `on`, a node uses v2 with contacts that speak it and
>   falls back to version 1 when v2 does not get through; it advertises in both. Refusing version 1 from a contact that
>   speaks v2, which drafts up to 0.9 did by themselves after the first ratchet, is now what `enforce` does.
>
> **What changed from draft 0.8 to 0.9**, found by implementing conversations:
> - *Tags no longer cover the route and the region codes* (6.2, 8). A region code is computed from the body, and the body
>   ends in the tag, so a tag over the codes could not be computed: no encrypted packet could be sent to a region.
> - *Said exactly now:* the numbers of the inner types, the flags of a `TEXT`, how a `PATH` is laid out (14, 15), and what
>   acknowledges a direct message when no route is stored (15).
>
> **What changed from draft 0.7 to 0.8**, found by implementing adverts:
> - *`LINK` alternates separately for flooded and zero-hop adverts* (12). A server's timers are locked together: with a
>   flood every 48 hours and a zero-hop advert every 2 in between, one common count gave every flood the same turn, so
>   distant nodes would have seen only links and no name for 30 days, or never a link.
>
> **What changed from draft 0.6 to 0.7**, all found by implementing the relay rules:
> - *The advert signature is made with the recovery bit cleared* (12). Draft 0.6 signed the bit as sent, but its value
>   is known only after signing: for about one timestamp in four no valid advert existed.
> - *Said exactly now:* the byte order of `chk` and the hash size of an empty path (6.2), the 184-byte limit of a body
>   (6.3, 7), and that a relay's path hash comes from its version 1 key (6.2).
>
> **What changed from draft 0.5 to 0.6:**
> - *P-384 identities, recovered from the signature*, as nextgens asked. The advert no longer carries the public key:
>   a receiver recovers it from a deterministic ECDSA signature and checks it against 4 bytes of the node's id. The
>   advert is 4 bytes longer than before (12). Version 1 contacts carry over through a link that the old key signs
>   (12, 24).
> - *P-384 for the frequent ratchet as well*, in place of X25519: a next key is 48 bytes, 16 pieces of 3 bytes (13.4).
> - *One side per step.* Each ratchet step takes a new key from one side only, against the other side's current key,
>   and the sides take turns (nextgens). Two new Diffie-Hellman values per step instead of three, and only the side
>   whose turn it is sends pieces (13.3, 13.5, 19). In the replayed chat: the first step after 7 messages as before,
>   17 steps instead of 15, and a quarter less airtime for the key pieces of both ratchets together.
> - *MIKE identities* are swapped in the first MIKE step and checked against a 16-byte hash in the advert (19).
> - *Adverts are v2 only.* A node sends a version 1 advert only when its user asks for one, for example with the CLI
>   command `advert.v1` (24).

## How to read this document

| If you are... | Read | Time |
|---|---|---|
| curious what v2 is | Part A (sections 1 to 5) | 15 minutes |
| writing relay (repeater) code | Part A, then Part B (6 to 10) | 1 hour |
| writing endpoint code (companion, server) | everything, Part C (11 to 19) in detail | an afternoon |
| reviewing the security | Part A, Part C, then sections 20 and 23 | an afternoon |

Most sections start with **In short**, one or two plain sentences. The rest of the section is the exact rule.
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
speaks both keeps two separate stacks side by side; the one difference in its version 1 behaviour is that its
automatic adverts go out as v2 (section 24).

## 2. Goals and non-goals

**In short:** everything a node acts on is authenticated, replays fail, keys keep moving forward while two nodes
talk, no packet is spent on it, and the code stays small.

1. **Every packet a node acts on is authenticated**, by a 64-bit *tag* or a signature, and every byte that
   decides how it is handled (kind, length, inner type) is covered, except route and scope (6.2). The exceptions are the
   diagnostics, trace and discovery (sections 9 and 10), whose results never feed a decision.
2. **Replays fail**: every message has its own key from its *epoch* and its number, a window refuses repeats, old
   epoch keys are deleted, and every answer is bound to its question. What is left after a reboot is listed in
   section 20.
3. **Forward secrecy and healing after a compromise** for everything between two nodes: while they talk, their
   keys move to a new epoch built from a fresh one-time key of each side in turn, and the old keys are deleted. Where
   both ends support it, a post-quantum exchange is mixed in as well (section 19).
4. **No extra packets for security.** There is no handshake: the next one-time keys travel in a few bytes of
   the messages themselves. The first message to a contact goes out at once.
5. **Little metadata in clear.** Who talks to whom shows only as a 2-byte *pair id* that changes with every
   epoch. What a message is (text, request, CLI, path) is inside the encryption.
6. **Relays need no keys and no state beyond today's**: a duplicate table, the path rules, the scope. No packet
   can make a relay transmit more than twice.
7. **Small code.** One data format for everything between two nodes, two one-shot formats (anonymous request,
   channel post), one cipher family. No compatibility machinery.

**Non-goals:** authenticating the path against relays (impossible: relays share no key with the endpoints,
section 23), hiding packet length, hiding that a node transmits.

**The link this is designed for.** Airtime and loss decide most choices here, so they are based on a real link: two
companions 5 to 8 hops apart on a busy mesh (SF7, 62.5 kHz, coding rate 4/8), 32 messages, 131 attempts.

| Per attempt | Arrived |
|---|---|
| direct text | 42 % one way, 25 % the other |
| flooded text | 88 % |
| path reply to a flooded text that arrived | 69 % |
| direct `ACK` for a direct text that arrived | 34 % |

One flood was repeated by at least 75 relays, a message took about four attempts, and a flood's round trip took 8 to
15 seconds. So a byte in a flood costs about ten times a byte in a direct packet, and anything that needs
one particular packet to arrive fails often.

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
| `ADVERT` | a node announces itself (signed) | 104 + data |
| `DATA` | everything between two nodes: texts, requests, logins, CLI, room posts | content + 13 to 18 |
| `ACK` | "message received", only the two ends can make it | 8 to 13 |
| `ANON`, `ANON_RE` | a question to a server without logging in, and its answer; also a first introduction | content + 57, + 16 |
| `GROUP` | a channel post | content + 18 |
| `TRACE` | a link probe that collects SNR per hop | 5 + route |
| `CONTROL` | "neighbours, please introduce yourselves" | 3 |

### Who does what

- **Relays** check the checksum, drop duplicates, apply the hop limit and the region scope, and forward. They
  never decrypt anything and hold no keys (Part B).
- **Endpoints** (companions, room servers, repeaters when you talk to them) keep a small *pair state* per
  contact. Each message has its own key. The two sides take turns to bring a new one-time key: while it is a side's
  turn, each of its messages and acknowledgements carries 3 bytes of it, and once the other side holds it,
  both move to a new epoch with fresh keys (Part C).
- **Channels** keep today's model, a shared key; every post carries an 8-byte tag, a timestamp and a nonce
  against replays, and can optionally be signed by its sender (section 18).
- **Version 1 stays** for everyone who does not speak v2. A contact that does is switched once v2 works both ways, and
  soon after that nothing in version 1 is accepted from it any more (section 24).

## 4. A message from Alice to Bob, step by step

**In short:** Alice learns Bob's key from his advert and sends at once; the first answer tells her the route;
after some messages, the pair moves to a fresh epoch without any extra packet.

```
 Alice                                              Bob
   |                                                  |
   | <-------------- ADVERT (signed) ---------------- |  1. Bob's key, name and role
   |                                                  |
   | --------------- DATA: TEXT, epoch 0, n = 0 ----> |  2. keys from both identities; by flood
   | <-------------- DATA: PATH, epoch 0, n = 0 ----- |  3. "your route to me", and "received"; by flood
   | --------------- DATA: PATH, epoch 0, n = 1 ----> |  4. "and your route to me"; direct
   |                                                  |
   | --------------- DATA: TEXT, epoch 0, n = 2 ----> |  5. direct; 3 bytes of Alice's next key ride along
   | <-------------- ACK ---------------------------- |
   |                 ... more messages ...            |
   | <-------------- DATA: TEXT, epoch 1, n = 0 ----- |  6. Bob holds Alice's next key: a fresh epoch
```

1. Alice recovers Bob's key from the signature of his advert, so she knows it really is Bob's (section 12).
2. Alice and Bob each derive the same *epoch 0* keys from their two identity keys, with no packet exchanged.
   Alice sends her first message at once, by flood because she has no route yet (section 13.2).
3. A message that came by flood is answered with a `PATH` packet that carries the route and the
   acknowledgement together (section 15).
4. Alice returns the route Bob's answer took, so Bob can reach her directly too.
5. Alice has the first turn (her id sorts first), so every message she sends, and every `ACK` she makes,
   carries 3 bytes of her next one-time key, coded so that 16 of them are enough to rebuild it, whichever were lost
   (13.4).
6. Once Bob holds Alice's next key, he moves to epoch 1 before his next message: its keys come from a fresh
   Diffie-Hellman value with her new key and the value of epoch 0 (later steps use two fresh ones, 13.5). Alice
   follows when his first epoch 1 message opens. Now it is Bob's turn to bring a new key. Each side keeps only its
   receive chain of epoch 0, for late packets, until the next step. After that step, a key stolen later no longer
   opens what was sent before, except in epoch 0, whose keys can be computed again from an identity key (23).

## 5. Terms used in this document

| Term | Meaning |
|---|---|
| node | any MeshCore device |
| relay | a node forwarding a packet that is not addressed to it |
| endpoint | a node that sends or receives a packet's content |
| flood, direct | sent to everyone (each relay repeats once), or along a known path of relays |
| path | the list of relay hashes in the envelope; relays write it |
| region, scope | a named area of the mesh; a scoped flood is only repeated by relays of that region |
| advert | a signed packet in which a node announces itself; its key is recovered from the signature |
| id | 32 bytes derived from a node's public key, by which the protocol names the node (section 11) |
| pair state | the keys and counters two endpoints keep for each other; on flash |
| epoch | the span between two P-384 ratchet steps of a pair; the pair moves to the next while it talks |
| generation | the same for the MIKE ratchet, which runs beside it and more slowly (section 19) |
| turn | which side brings the new key for the next step of a ratchet; the sides alternate (13.5) |
| candidate | the next one-time key of the side whose turn it is, sent piece by piece inside its messages |
| message id | 4 bytes that stay the same in every retry of a message |
| introduction | how a client starts, or starts again, a pair with a server that does not know it, or how a companion restarts one |
| ratchet | the step to a new epoch or generation; old keys are deleted |
| pair id | 2 bytes that tell a receiver which pair a `DATA` packet belongs to; new every epoch |
| inner type | the first byte inside an encrypted `DATA` packet: text, request, login, ... |
| tag | the 8-byte authentication code that proves a packet was made by a key holder and not changed |
| nonce | a value that must never repeat under the same key |
| hint | the first byte of a node's id, used only to skip packets that are not yours |
| forward secrecy | a key stolen later does not open messages recorded earlier |
| post-compromise security | after a key is stolen, the pair heals once fresh keys have been exchanged |
| replay | an old packet recorded and sent again |
| `on`, `enforce` | the settings of section 24: v2 where possible, or nothing but v2 with nodes that speak it |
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
- **`plen`**: bits 5..0 are the hop count, bits 7..6 the hash size minus one. A flood, and any path
  with hops, uses hashes of **2 to 4 bytes**; a 1-byte hash size is dropped (except in `TRACE`, section 9). A direct
  packet without hops is sent with `plen` = 0, also by the relay that removes the last hash; a receiver ignores the
  hash size of a direct packet without hops. The path is at most 64 bytes, so at most 32 hops with 2-byte hashes.
- **`path`**: the only field a relay changes, together with its length in `plen`. A relay's hash is the first 2 to 4
  bytes of its version 1 public key, as today, whether or not it has a v2 identity: routes learned in version 1 are
  used for v2 packets too (section 24).
- **`body`**: the kind's content (6.4).
- **`chk`**: CRC-16/ARC (polynomial `0x8005`, deliberately not the radio's `0x1021`) over
  `hdr ‖ scope ‖ plen ‖ path ‖ body`, sent little-endian. It catches every error of up to three flipped bits
  at this length, so a copy the radio damaged without noticing is dropped instead of being relayed as a new packet.

The header byte with its route bits cleared is called **`H`** in the rest of the document. Every tag, and the signature of
an advert, covers `H` and the whole body, so version, kind and content cannot be changed without the packet failing at its
receiver. Route and scope are not covered: the region codes are computed from the finished body (section 8), so nothing
in the body can depend on them, and a relay that wants to misroute a packet can do so anyway.

### 6.3 Sizes

- `body` is at most 184 bytes, and `scope ‖ body` at most 186. That is 184 bytes of body with one region or none, 2
  bytes fewer for each further region and 1 for the count. Text limits in this document assume one region or none.
- The largest packet is 1 + 186 + 1 + 64 + 2 = 254 bytes (header, scope and body, `plen`, path, `chk`), inside
  LoRa's 255.

### 6.4 Kinds

| Kind | Name | Body | Length | Section |
|---|---|---|---|---|
| 0 | `ADVERT` | `id4 ‖ ts4 ‖ sig96 ‖ data` | 104 + data (data at most 80) | 12 |
| 1 | `DATA` | `pid2 ‖ ad ‖ C ‖ T8` | content + 13; + 3 from the side whose turn it is; + 2 with a MIKE piece | 13 |
| 2 | `ACK` | `[fec3 ‖] [fem2 ‖] ack8` | 8 to 13 | 15 |
| 3 | `ANON` | `hint(R) ‖ E ‖ C ‖ T8` | content + 57 | 17 |
| 4 | `ANON_RE` | `rid4 ‖ r4 ‖ C ‖ T8` | content + 16 | 17 |
| 5 | `GROUP` | `chan2 ‖ ts4 ‖ r4 ‖ C ‖ T8` | content + 18 | 18 |
| 6 | `TRACE` | `tag4 ‖ flags ‖ route` | 5 + route | 9 |
| 7 | `CONTROL` | `want ‖ tag2 ‖ [since4]` | 3 or 7 | 10 |
| 8..11 | reserved | forwarded by relays, ignored by endpoints (section 7) | | |
| 12..15 | reserved | dropped | | |

There is no separate request, response, path return, login or CLI packet: each is an *inner type* of `DATA`
(section 14). An observer sees that two nodes exchange packets, not what they are.

## 7. Relay rules

**In short:** check, de-duplicate, forward as MeshCore does today. A relay never needs to understand a body,
except adverts, traces and discovery.

A relay handles each received v2 packet in this order:

1. **Drop** it if any of these holds: kind 12 to 15; bad `chk`; a 1-byte path hash size on a flood or on a path with
   hops (`TRACE` excepted); a path longer than 64 bytes; a route-3 count outside 2 to 4; a region code `0x0000` or
   `0xFFFF`; `body` longer than 184 bytes or `scope ‖ body` longer than 186. The `chk` check comes
   before the duplicate check, so a damaged copy is neither delivered nor relayed as new.
2. **Duplicates:** look the packet up in the existing duplicate table by
   ```
   dup = KDF("dup", H ‖ scope, body; 8)
   ```
   The path is left out, so the same packet arriving by two routes is one packet. For an `ADVERT` the scope is left
   out as well, because its signature does not cover it: one advert stays one packet whatever its scope. (`TRACE`
   adds its leg, section 9.)
3. **Adverts:** recover the key from the signature and check it against the advert's `id4` (section 12), as
   MeshCore relays verify adverts today, and drop the advert if that fails.
4. **Forward** as MeshCore does today: flood and direct forwarding, the hop limit, and the region rules of
   section 8. A relay that writes the path recomputes `chk`.

`ADVERT`, `TRACE` and `CONTROL` are also processed as a node does (sections 9, 10, 12). Kinds 8 to 11 are forwarded
like any other kind although nobody uses them yet, so that a kind added later does not need every relay to be
updated first; an endpoint ignores them.

## 8. Region scope

**In short:** a scoped flood carries a 2-byte code per region; a relay repeats it only if it belongs to one of
those regions. A packet may name up to four regions.

A region is a 16-byte region key, as in MeshCore today (a hashtag region's key comes from its name). The code of
a packet for a region is

```
code = KDF("scope", region_key, H, body; 2)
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
- The endpoints' tag does not cover the scope (6.2): a relay that strips or changes a code sends the packet elsewhere, but
  cannot change what it says. The limit of four regions keeps a list from being used to go around relays that limit
  unscoped floods.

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
   `KDF("dup", H, body, leg; 8)`;
3. if it is new: marks it, appends its SNR, recomputes `chk` and forwards it. Otherwise it drops it.

At `i = 2L - 1` the trace is back, and the sender matches `tag4`.

A relay listed twice on one leg forwards only the first time, so the trace dies there: it can neither loop nor make
the same relays answer each other. One trace costs at most `2L` transmissions, the sender's included, and at most
two per relay, about the same as a message out and its reply back along that route. Nothing in a trace is
authenticated: its SNR values are a diagnostic and never feed route choice.

## 10. Discovery

**In short:** "neighbours, please introduce yourselves"; they answer with their normal signed advert, which also
says how well they heard the question.

```
body = want ‖ tag2 ‖ [since4]
```

`CONTROL` is sent direct with an empty path and is never forwarded. `want` has bit `r` set for each role `r`
(section 12) the sender is looking for; `tag2` is random. With `since4` (`LE32`, seconds) only nodes answer
whose name, position or the like changed at that time or later. A node of such a role answers with an `ADVERT`, sent
direct with an empty path, after a random delay of up to `T_DISC_J`, and at most `N_DISC` times in `T_DISC` however many
requests arrive. A node that does not want to be found, or a repeater that does not repeat, does not answer. A `CONTROL` that
arrives inside a version 1 packet is dropped: it could come from afar.

That advert carries one field, `HEARD` (section 12): the request's `tag2`, the SNR it arrived with, so the asker learns the link
in both directions, as today, and the node's version 1 key, so that an app of today knows whom it sees. The answer is signed
like any advert, so it cannot be forged under a known v2 key; the version 1 key in it is the node's own claim, no more than
in version 1, and links nothing (that takes `LINK`).

One question goes out per search. Version 1 nodes do not understand this one, while nodes with the setting `on` (24) answer
both, so a node asks in version 1 with `on` and in v2 with `enforce`.

---

# Part C: Between endpoints

## 11. Notation and primitives

**In short:** one cipher family (Ascon) for encryption, key derivation and random numbers, the curve P-384 for
signatures and key exchange, and MIKE for the post-quantum part.

| Notation | Meaning |
|---|---|
| `a ‖ b` | concatenation |
| `x[i:j]` | bytes `i` up to but not including `j` |
| `LE16(n)`, `LE32(n)` | `n` as 2 or 4 bytes, little-endian |
| `ts4`, `r4`, `T8`, ... | the digit is the length in bytes |
| `KDF(label, x1, x2, ...; n)` | Ascon-CXOF128 (NIST SP 800-232) with customization string `"mcv2/" ‖ label`, over the inputs each prefixed by its length as one byte; output `n` bytes |
| `SIV(k, ad, p)` | encryption with a synthetic IV: `T8 = KDF("siv", k, ad, p; 8)`, `C = p ⊕ KDF("stream", k, T8; len(p))`; returns `C ‖ T8`. Opening recomputes `T8` from the decrypted `p` and compares |
| P-384 | the NIST curve (FIPS 186-5, SEC 2 `secp384r1`) of every v2 public key except MIKE's; a vendored, reviewed implementation. A public key is sent and stored as its x-coordinate, 48 bytes. In formulas for keys and signatures, `n` is the order of the curve; elsewhere it is a message number |
| `ECDH(x, P)` | the x-coordinate (48 bytes) of `x` times the point whose x-coordinate is `P` |
| `MIKE.keygen`, `MIKE.dh`, `mdh` | the MIKE key exchange, level I parameters, and the form in which it is used (section 19) |
| `I_X`, `i_X` | node X's long-term MIKE identity key, public and private (section 19) |
| `s_X` | node X's secret seed, 32 bytes from `generate` when the identity is made; the rest of the identity comes from it, and an exported identity is this seed |
| `d_X`, `Q_X` | X's identity key: `d_X = KDF("p384.id", s_X; 64)` mod (`n` − 1), plus 1, and `Q_X` its public key |
| `id_X` | `KDF("id", Q_X; 32)`: how the rest of this document names node X |
| `sign_X(m)` | ECDSA over P-384 with SHA-384, the nonce of RFC 6979 (deterministic), and `s` at most `n`/2 (12): 96 bytes `r ‖ s`, plus one recovery bit |
| `hint(X)` | `id_X[0:1]`: a 1-byte lookup hint, never authentication |
| `generate(n)` | `n` bytes from the node's random generator, see below |

**Random numbers.** The generator is an Ascon sponge whose state is kept across reboots. It is seeded on first boot
with at least 32 bytes from the hardware: the chip's random number generator, or radio noise where a chip has none.
Before every seed, every one-time key pair (13.5) and every `e` (section 17) it absorbs at least 16 fresh bytes from
the same source, and it is mixed at every ratchet (13.5). The fresh bytes are not optional: the state is on flash next
to the keys, so without them someone who copied the flash could compute every later key.

Rules that apply everywhere:

- Every key given to `SIV` is meant for one plaintext only. If a key is ever used twice (a counter lost in a
  reboot), `SIV` reveals only whether the two plaintexts were equal, nothing else.
- If an `ECDH` input is not the x-coordinate of a point on the curve, or the result would be the point at infinity,
  the node abandons the operation silently. MIKE has its own checks (section 19).
- Time values marked "flood RTT" in section 21 come from the LoRa preset.

## 12. Adverts

**In short:** a node's signed self-introduction. The node's key is not in it: a receiver recovers the key from the
signature and checks it against 4 bytes of the node's id. Fields are labelled so new ones can be added later.

```
body = id4 ‖ ts4 ‖ sig96 ‖ data              id4 = id_S[0:4]
sig  = sign_S(H ‖ id4 ‖ ts4 ‖ data with R cleared)
```

The signature covers the kind and the whole body: a byte appended, removed or changed makes the check below fail. It
leaves out the route and the scope, so a stored advert can be passed on, as MeshCore does today when a user shares a
contact with a neighbour or exports it as a link. The flag `R` (below) comes out of the signing, so it is signed as 0
and set afterwards; a receiver clears it before the check. A node signs each advert it sends anew, with the current `ts`.

**Checking an advert.** The receiver recovers the signer's public key from `r`, `s`, the flag `R` and the signed
bytes (SEC 1, 4.1.6), and accepts the advert only if:

1. `r` and `s` are between 1 and `n` − 1, and `s` is at most `n`/2;
2. a key is recovered, and its id starts with `id4`;
3. `ts` is greater than the last accepted `ts` for that key.

Every signature recovers *some* key, so a changed advert does not fail by itself: it yields another key. `id4` makes
it fail, at every relay, except once in 2^32. Low `s` gives each advert one encoding: `(r, n − s)` with the other `R`
is valid too, and would flood again as a new packet. `R` saves trying both candidate points; it needs no signature,
because a changed `R` yields another key as well. The rare `r` whose point
has an x-coordinate of `n` or more (about 2^-194) cannot be recovered and makes the advert invalid. A receiver that
already holds the contact compares the whole key. A recovery costs about one signature check: 153 ms on an nRF52840
and 82 ms on an ESP32-S3, measured, against 18 ms (with the nRF52840's CryptoCell) and 86 ms for today's Ed25519.

`data` is one flags byte, then fields written as `type(1) ‖ len(1) ‖ value`:

| Flags bits | Meaning |
|---|---|
| 1..0 | role: 0 companion, 1 repeater, 2 room server, 3 sensor |
| 2 | `FWD`: forwards v2 packets (for display; no rule depends on it) |
| 3 | `PQ`: takes part in the post-quantum exchange; an advert without `LINK` can then carry `MIKEH` (section 19) |
| 4 | `V2O`: accepts only v2 (section 24) |
| 5 | `R`: parity of the y-coordinate of the signature's nonce point, for recovery; 0 in the signed bytes |
| 7..6 | reserved, 0 |

| Field type | Value |
|---|---|
| 1 `NAME` | UTF-8, at most 32 bytes |
| 2 `POS` | latitude `LE32`, longitude `LE32`, signed, in 10^-6 degrees |
| 3 `HEARD` | only in an answer to `CONTROL`: `tag2`, then the SNR of the request in quarter dB, signed (1 byte), then the version 1 key (32 bytes) (section 10) |
| 4 `LINK` | `V[0:4] ‖ sig_V("mcv2/link" ‖ Q_S)`: 68 bytes, the node's version 1 key `V` vouching for its v2 key (below) |
| 5 `MIKEH` | `KDF("mike.idh", I_S; 16)`: the MIKE identity the node will send (section 19) |
| others | reserved; a receiver skips a field whose type it does not know |

`data` is at most 80 bytes; flags, a 32-byte name, a position and `MIKEH` take 63.

**Link to the version 1 identity.** A v2 identity has a new key, so nothing ties it to the node's version 1 contact
unless the old key says so. In `LINK`, `sig_V` is the Ed25519 signature that the node's version 1 key `V` makes over
its v2 key. A receiver looks for version 1 contacts whose key starts with `V[0:4]`, verifies the signature, and from
then on treats the v2 identity as that contact (section 24). An advert with `LINK` has no name, no position and no
`MIKEH` (data 71 bytes); the MIKE identity is not used until an advert with `MIKEH` has arrived. With the setting
`on` (24) every v2 advert carries `LINK`, because the name and the position are in the version 1 advert sent with it. With
`enforce` there is no version 1 advert: for `T_LINK` after the identity was made every second advert carries `LINK`,
starting with the first, and the ones between bring the name, the position and `MIKEH`. Flooded and zero-hop adverts are
counted separately, because a server's timers run in a fixed ratio and one kind could otherwise always get the same turn.
Answers to `CONTROL` are not counted and carry no `LINK`. A node that saw no `LINK` shows the
v2 identity as a new contact. A link is only as strong as the version 1 key: whoever holds that key can link it to a
v2 key of their own, so an app shows a linked contact as linked, not as verified in person.

## 13. Conversations between two nodes

The design of this section follows nextgens' proposals: next keys coded into the messages themselves, and ratchet
steps that take a new key from one side at a time. Where this draft adds to them or departs from them, the text says so.

### 13.1 Overview

**In short:** no handshake. Two nodes start from keys their identities give them. While they talk, the side whose
*turn* it is carries a little of its next one-time key in each message; once the other side holds it, both *ratchet*
to a new epoch with fresh keys, delete the old ones, and the turn passes to the other side.

| Property | Where it comes from |
|---|---|
| No extra packets | the next one-time key travels in 3 bytes of every `DATA` and `ACK` of the side whose turn it is, fountain-coded (13.4); the MIKE keys in 2 more where needed (19) |
| Works on lossy links | 16 received pieces rebuild a 48-byte key, whichever were lost |
| Authentication | the 8-byte tag on every message, and both identities mixed into every new epoch (13.5); with MIKE identities as well where both sides support it (section 19) |
| Forward secrecy | an epoch's send chain is deleted at the next ratchet, its receive chain at the one after |
| Healing after a compromise | every ratchet mixes a fresh one-time key, from each side in turn |
| Replay protection | one key per message from its epoch and number, a window per epoch (13.3) |

What a thief gets who copies a node's flash, exactly:

- **Before the theft:** the messages of the current epoch, both ways, and those received in the previous epoch.
  Nothing older, except epoch 0 where the stolen identity key is enough to compute its keys again (23).
- **After the theft:** everything until the first ratchet with a one-time key that the robbed node drew after the
  theft from fresh hardware randomness (section 11): the second or the third ratchet, depending on whose turn it
  was. The steps before it use the robbed node's stored keys, or the peer's new key against them. A thief who also
  takes part in the conversation while it lasts can stay in it.

Forward secrecy is *eventual*: it moves with the conversation, not with the clock. A pair that stays silent keeps its
keys until it talks again. Messages of epoch 0 rely on the identity keys alone (13.2, 23).

**How long epoch 0 lasts.** On a clean link, about 17 messages, because the side whose turn it is sends one piece in
each of its messages and one in each `ACK` of the other's. On the lossy link of section 2 the pair reaches epoch 1
sooner, because every retry and every path reply carries another piece: replaying 211 real chat messages with that
link's losses, the first ratchet came after about 7 messages, and in a purely one-way conversation after about 8.
Sending the whole key in the first message instead would save about five messages, but it adds 45 bytes to a flood:
some 16 seconds of airtime across that mesh for every new contact, against 1.1 seconds for a 3-byte piece.

### 13.2 Pair state

**In short:** each node keeps, per contact it has talked to, 220 bytes of keys and counters on flash; epoch 0
comes from the two identity keys, so the first message needs no exchange.

| Field | Bytes | Meaning |
|---|---|---|
| `RK` | 32 | the epoch's root key; both chain keys are derived from it |
| `CKr_prev` | 32 | the receive chain of the previous epoch, for late packets |
| `cur` | 48 | on our turn the peer's current public key; otherwise our own current private key (13.5) |
| `next` | 48 | on our turn our candidate, the private half of our next one-time key (`C'` is computed from it); otherwise the peer's candidate, once decoded |
| `kept` | 48 | the Diffie-Hellman value kept from the last step for the next one (13.5) |
| `epoch` | 1 | the current epoch number |
| `n_send` | 2 | own message number in this epoch |
| windows | 2 × 4 | receive windows of the current and previous epoch (13.3) |
| flags | 1 | `TURN` (it is our turn), `PEER_CAND` (peer's candidate decoded), `PEER_ACKED` (peer has decoded ours) |

A pair that takes part in the post-quantum exchange adds 369 bytes (section 19). The state is created when the first
message to or from the contact is handled; the node whose turn it is draws its first candidate then, and the state is
on flash before that candidate's first piece is sent. In RAM a node needs only the pair ids it expects (at most 6
bytes per contact) and, for pairs in the middle of an exchange, the pieces collected so far (13.4); the rest can be
read from flash when a pair id matches.

**How many pairs.** A node reserves flash for `N_PAIR` pairs when it is built, so that a pair's state always has its
place. When all places are taken, a companion starts no new pair and drops none: a new contact simply stays on
version 1, or cannot be written to if it has no version 1 key (section 24), until the user deletes a contact that has
a pair. A server drops its oldest client, as today; that client introduces itself again (13.7).

**Epoch 0.** For a pair `X`, `Y`:

```
RK_0 = KDF("boot", ECDH(d_X, Q_Y), id_lo, id_hi; 32)
```

`id_lo` and `id_hi` are the two ids, sorted as byte strings. In **every** epoch the send chain `CK_s` of the
node with `id_lo` is `KDF("ck.lo", RK; 32)` and the other's is `KDF("ck.hi", RK; 32)`. The node with `id_lo` has the
first turn; `cur` starts as the peer's identity key on its side and as its own private identity key on the other, and
`kept` as `ECDH(d_X, Q_Y)` on both. A pair also has a second root key, `RQ`, which only the MIKE ratchet changes
(section 19), and from it a second pair of chains made in the same way: `CQ_s` is `KDF("ck.lo", RQ; 32)` or
`KDF("ck.hi", RQ; 32)`. Until the first MIKE ratchet, and always in a pair without MIKE, `RQ` is `0^32`. Epoch 0 from
the identity keys happens once per pair; a pair that must start again does so as in 13.7. A client's pair with a
server starts from an introduction instead (section 17).

### 13.3 Data

**In short:** each message names its pair by a 2-byte id, carries its epoch and number, on the sender's turn three
bytes of its next key, and a tag; its key comes from the sender's two chains and its number.

```
k_n   = KDF("msg", CK_s, CQ_s, LE16(n); 32)   key of message n under the sender's two chains
pid   = KDF("pid", CK_s; 2)                   the sender's pair id for this epoch

ad    = fe ‖ LE16(n) [‖ fec] [‖ fem]
body  = pid2 ‖ ad ‖ SIV(k_n, H ‖ pid2 ‖ ad, inner)
```

| Field | Bytes | Meaning |
|---|---|---|
| `pid2` | 2 | which pair this is, for the receiver; changes every epoch |
| `fe` | 1 | bits 2..0 the epoch, bits 7..3 flags |
| `n` | 2 | the sender's message number in this epoch, from 0 |
| `fec` | 0 or 3 | one coded piece of the sender's candidate (13.4); present exactly when the step that ends the packet's epoch is the sender's turn |
| `fem` | 0 or 2 | one coded piece of the sender's MIKE key, only if `MK` is set (section 19) |

| `fe` flag | Meaning |
|---|---|
| bit 3 `GEN` | the lowest bit of the sender's MIKE generation (section 19); 0 in a pair without MIKE |
| bit 4 `PQ` | "I take part in the MIKE ratchet" (section 19); in every `DATA` once the node has its own MIKE key |
| bit 5 `PQH` | "I have `RQ'` of the next MIKE step on flash", so also "I hold your MIKE key", if you sent one (section 19) |
| bit 6 `MK` | `fem` is present |
| bit 7 `V2O` | "I accept only v2 from you" (section 24) |

Epoch numbers: `0` is epoch 0 only; `1` to `7` are the active epochs, and the one after `7` is `1`. Three bits are
enough, because a receiver only ever accepts three neighbouring epochs. Every node must be able to read a packet
with `fem`, and one without MIKE skips it. Both sides know whose turn it is in each of the three epochs a receiver
accepts (13.5), so the receiver knows whether `fec` is there before it opens the packet. Two differences from
nextgens' format: `pid2` is added, because that format does not address pairs, and its `hint` byte is left out,
because an epoch has exactly one candidate, so the epoch already names it.

The receiver:

1. finds the pair whose expected `pid` for the current, previous or next epoch matches (13.6); `pid` is a
   lookup only, and a collision just means one more tag to check;
2. derives `k_n` and opens the `SIV`; on failure drops the packet and changes nothing;
3. refuses `n` below the epoch's window of `N_WIN` numbers or already marked in it, then marks it;
4. only then takes in the pieces and the flags (13.4, 13.5, 19), and handles the message (section 14).

`n` belongs to the epoch: a MIKE ratchet changes neither the numbering nor the window. The chain keys stay until
their ratchet and each `k_n` is derived from them directly, so lost or reordered packets need no stored keys. A
send chain is deleted at the next ratchet of its own axis, a receive chain at the one after (13.5, 19).

### 13.4 The next key, a little in every message

**In short:** the side whose turn it is cuts its candidate into 16 symbols of 3 bytes; each of its messages and
`ACK`s carries one coded piece, and any 16 pieces that arrive (rarely 17) give the whole key back.

- The candidate `C'` is a P-384 public key, 48 bytes, `K = 16` symbols of 3 bytes. An equation's coefficients apply
  to each of the 3 bytes alike.
- A piece is one equation, numbered `m`. Message `n` carries equation `n`. The `ACK` for the peer's message `n`
  carries equation `0x8000 + n`. The two ranges never meet, because a sender's `n` stays below `0x8000`.
- An equation is either a source symbol (row `m` of the identity) or a recovery symbol, a combination of all `K`
  symbols in GF(2^8) (polynomial `0x11B`) with coefficients `KDF("fec", epoch, LE16(m); K)`.
- Order: equations `0` to `FEC_HEAD - 1` are source symbols, the next `FEC_MID` are recovery symbols, then the
  remaining source symbols, then recovery symbols for every later `m`, including all from `0x8000`.
- The receiver collects equations only from authenticated packets of the current epoch, at most `FEC_MAX`. Once it
  holds `K` independent ones it solves them (Gaussian elimination). `K` equations are enough in more than 99 % of
  cases, at any loss rate.
- A candidate never changes within an epoch. This is why it is on flash before its first piece is sent.

### 13.5 Ratchet

**In short:** the two sides take turns. The side whose turn it is brings a new key; once the other side holds it,
both move to the next epoch, with two fresh Diffie-Hellman values and one kept from the step before, and the turn
passes to the other side.

**Turns.** The node with `id_lo` has the first turn, and every step passes the turn to the other side. Each side
keeps whose turn it is in the flag `TURN`; the epoch number cannot tell, because it goes from 7 to 1. The packets a
receiver accepts are of the previous, current or next epoch, and whose turn it was in each follows from `TURN`.

**Holding the candidate.** When the node whose turn it is not has decoded the peer's candidate, it computes `RK'`
(below), writes the pair state with the candidate to flash, sets `PEER_CAND`, and **only then** sends `ACKC` or moves
on. The order matters: once the peer has seen `ACKC` or a packet of the next epoch, it moves on as well, and a node
that had lost the candidate in a reboot could never follow.

**When.**
- The node whose turn it is not ratchets before its next message once `PEER_CAND` is set. It need not wait: the peer
  can always compute `RK'`, because it holds its own candidate and knows this node's current key.
- The node whose turn it is ratchets before its next message once `PEER_ACKED` is set (an `ACK` for one of its
  messages of the current epoch carried `ACKC`), and in any case when a packet of the next epoch opens.

If both move at the same moment, they arrive at the same keys.

**How.** For a step on `X`'s turn, with its candidate `c'_X` (public `C'_X`), the peer `Y`, and `K_Y` the candidate
that `Y` brought on its last turn (`Q_Y` before its first), `k_Y` its private half:

```
e1  = ECDH(c'_X, K_Y)           new x current       Y computes ECDH(k_Y, C'_X)
e2  = ECDH(c'_X, Q_Y)           new x identity      Y computes ECDH(d_Y, C'_X)
e3  = ECDH(d_X, K_Y)            identity x current  kept: it was e2 of Y's last step (kept, 13.2)
T   = id_lo ‖ id_hi ‖ e' ‖ C'_X ‖ K_Y               what both sides saw; e' is the new epoch number, 1 byte
RK' = KDF("ratchet", RK, e1, e2, e3, T; 32)
```

At the first step `K_Y` is `Q_Y`, so `e1` and `e2` are the same value, computed once, and `e3` is the value of epoch 0.
Each side computes two new values per step (one at the first), and keeps `e2` for the next step as `kept`.

`e2` and `e3` tie both identities into every epoch, so each ratchet authenticates the pair again; `e1` and `e2` carry
the fresh secret of `c'_X`, from which forward secrecy and healing come. `T` is the transcript: it binds the new key to
exactly the keys that were used, and `RK` brings in all earlier rounds. As nextgens advised, it holds only values that
cannot differ between the two sides at that moment: no counters, no flags, and nothing of the MIKE ratchet, which may
be a step ahead on one side. The chains of the new epoch follow from `RK'` and the order of the ids, as in 13.2, not
from who moved first: two nodes that move at the same moment would otherwise both send on the same chain.

**Why one side per step.** This is nextgens' design: a step costs two new Diffie-Hellman values instead of three, only
one side draws a key, and only that side sends pieces. Against draft 0.5, which took a new key from both sides at every
step, the replayed chat of 13.1 gave the first step after 7 messages as before, 17 steps instead of 15, 34
Diffie-Hellman values and 9 key pairs per side instead of 46 and 16, and 307 s of airtime for the pieces instead of
394 s. In a one-way conversation the first step came after 8 messages instead of 16, because the silent side has no
key to send. In the model (loss up to 60 %, reboots, replays, evictions), no pair got stuck and no message key was used
twice; pairs did get stuck when the candidate was not on flash before `ACKC`.

**The step**, the same for both sides:
1. for a packet of the next epoch: open it with the next epoch's keys; on failure change nothing;
2. keep the current receive chain as `CKr_prev` and its window as the previous one, and set `RK = RK'`;
3. the keys move on: the side whose turn it was keeps its candidate as `cur` (its own current private key now); the
   other wipes its old `cur`, keeps the peer's candidate as `cur`, and draws a candidate of its own. Both keep `e2` as
   `kept`, flip `TURN`, set `epoch = epoch + 1`, `n_send = 0`, a new window, and clear the collected equations,
   `PEER_CAND` and `PEER_ACKED`;
4. write the pair state to flash, then send, acknowledge or act under the new epoch.

**Precomputed.** The side whose turn it is computes `RK'` when it draws its candidate, the other once it has decoded
it. A node with one thread does this while nothing is expected: right after sending it has to turn its radio to receive,
and on the bench a calculation at that moment cost the acknowledgement. `RK'` waits in RAM until the ratchet (after a reboot it is computed again from flash). A packet of the next epoch
then costs a few `KDF` calls to try, so a forged one costs hardly more than any other. A P-384 `ECDH` takes 208 ms on an
nRF52840 in software (51 ms on its CryptoCell) and 108 ms on an ESP32-S3, measured; two per step.

**Generator.** At each ratchet a node also mixes `KDF("mix", RK', x; 32)` into its random generator, with `x` its own
private key used in the step (`c'_X` on the side whose turn it was, `k_Y` on the other): the peer's key, through
Diffie-Hellman, adds entropy that the peer cannot steer, and `x` keeps it unknown to the peer. This comes on top of the
fresh hardware bytes of section 11, never instead of them.

### 13.6 Which keys open a packet

| Packet epoch | `CK` chain | Note |
|---|---|---|
| current | from `RK` | |
| previous | `CKr_prev` | late packets of the last epoch; their `fec` is ignored |
| next | from the precomputed `RK'` (13.5) | on our turn always, otherwise needs `PEER_CAND`; commits the ratchet on success |
| any other | none | dropped |

The MIKE generation is found in the same way and independently of the epoch, so any epoch of this table can come
with any generation of the next one:

| `GEN` in the packet | `CQ` chain | Note |
|---|---|---|
| same as ours | from `RQ` | |
| different | first from `RQ'`, if it exists | the peer is a step ahead; commits the MIKE ratchet on success |
| | then `CQr_prev` | a late packet; its `fem` and `PQH` are ignored |

Each wrong guess costs one tag check. On success each axis takes its own step, if one is due, and then its own piece
and flag; on failure nothing changes.

### 13.7 Reboots and lost state

**In short:** the pair state survives a reboot. A client that a server has forgotten introduces itself again; two
companions start again when both users agree.

- **Send counter.** A node writes `n_send + N_SAVE` to flash before `n_send` passes the last value written
  (`N_SAVE` at a ratchet), and after a reboot continues from the written value. A message number therefore never
  repeats under one key, and `SIV` keeps even a repeat harmless.
- **Receive window.** The window is written to flash **before** the node acts on a message that changes something:
  `CLI`, `POST`, a login, a request that writes. Such a message never runs twice, whatever was recorded. Otherwise
  it is written with the next write of the pair state, so after a reboot a recorded `TEXT` may open once more; it
  has the same message id (section 14), and the app shows it once.
- **A write that fails or is cut off.** A pair's record is replaced whole or not at all: the old one stays valid
  until the new one is complete, so it is never deleted first. If a write fails, the node undoes the step in RAM as
  if the packet had never arrived or been sent: it sends nothing, acknowledges nothing and acts on nothing. The
  usual retry then covers it. If writes keep failing, sending to that contact fails visibly and never falls back to
  version 1. In the model, no pair got stuck with 30 % of the writes failing, or with power cuts in 10 % of them; a
  node that carried on regardless used message keys twice.
- **A server lost or evicted the pair.** Servers hold a limited number of clients and drop the oldest, so this is
  normal. The client's next login, after one that got no answer, starts with an introduction (section 17), which
  creates a new pair. In this draft every login does (16).
- **A companion lost the pair** (a restored identity, a deleted contact). Either side starts again with an `INTRO`
  (section 17). With the setting `on` (24) this happens by itself: after a text that v2 did not deliver, the introduction is one of the
  handshakes that follow texts acknowledged in version 1. The other side answers without asking. This adds no weakness: with
  `on`, whoever can suppress v2 packets gets version 1 anyway. With `enforce` nothing restarts by itself, because a restart gives
  up the protection of the old epochs, and a stolen identity key is enough to ask for one: the user of one side chooses
  "start again", the user of the other has to agree. A node SHOULD keep the pair state of a deleted contact while it has
  room.
- **The old state stays until the new one is proven.** A restart replaces a pair only when the first packet opens
  under keys that contain a fresh random value of the node that was asked (section 17). A recorded introduction
  therefore changes nothing.

## 14. Inner types

**In short:** the first byte inside every `DATA` packet says what it is. Onlookers cannot tell a text from a
login or a CLI command. Messages carry an id that all their retries share.

| No. | Inner type | Content | Answered by |
|---|---|---|---|
| 1 | `TEXT` | id, flags (1 byte, reserved, 0), text (at most 162 bytes, 22) | `ACK` |
| 2 | `REQ` | id, request type, data | `RESP` |
| 3 | `RESP` | the request's id, data | |
| 4 | `PATH` | `plen` and path as in the envelope (6.2); then nothing, or the 4-byte id it acknowledges, or a complete inner type, which is longer (section 15) | see section 15 |
| 5, 6 | `LOGIN1`, `LOGIN2` | only in `INTRO` and `INTRO_RE`, section 16 | |
| 7 | `LOGIN3` | id, since (`LE32`), tags, version 1 key and proof, section 16 | `RESP` |
| 8 | `CLI` | id, command | `CLI_RE` |
| 9 | `CLI_RE` | the command's id, reply | |
| 10 | `POST` | id, from a server also the author (first 4 bytes of its key as the server knows it, section 16), text | `ACK` |
| 11, 12 | `INTRO`, `INTRO_RE` | only in `ANON` and `ANON_RE`, section 17 | |
| 13 | `NEW` | id; the first packet of a pair between companions (section 17) | `ACK` |

A receiver drops an inner type it does not know, after the pieces and flags of the packet have been taken in (13.3).

**Message id.** `id` is `LE32`: the sender's clock in seconds when the message was first sent, raised by one as
often as needed so that it is never used twice towards the same peer. Every retry of a message is a new packet with
a new `n` and the **same** id. It also serves as the message's timestamp. The receiver keeps the last `N_ID` ids of
a pair it is talking to, and when an id comes again with the same inner type it does not act on it again: it
acknowledges, or repeats the answer if it still has it, and otherwise answers empty. Version 1 recognises a retry the
same way, by its timestamp.

An answer carries the id of its question inside the encryption, so it can answer only that question, of that pair.

## 15. Acknowledgements and routes

**In short:** a direct message is acknowledged by a packet of 8 to 13 bytes that only the two ends can compute; a
flooded one by a sealed packet carrying the route and the acknowledgement or the answer together.

```
ACK body = [fec3 ‖] [fem2 ‖] ack8
ack8     = KDF("ack", k_n, H, st, [fec3 ‖] [fem2]; 8)
```

`k_n` is the key of the acknowledged message, `fec3` a piece as in `DATA` (13.4), there when the message is of the
current epoch and it is the acknowledging side's turn, `fem2` a MIKE piece under the rules of section 19, and `st` one
byte that is not sent. The length (8, 10, 11 or 13 bytes) shows which pieces are there. An `ACK` sent by
flood carries them like a direct one. `st` is the sum of:

| Value | Meaning |
|---|---|
| 1 | `ACKC`: "I hold your candidate for this epoch" (13.5); only from the side whose turn it is not |
| 2 | `PQH` |
| 4 | the message was from our previous epoch: no `fec3` and no `ACKC` |
| 8 | the message was from our previous MIKE generation: no `fem2` and no `PQH` |

The sender of a message tries the nine possible sums against its unacknowledged messages. So an acknowledgement
moves the key exchange forward for 3 bytes, and conversations in which only one side talks ratchet as well.

- **A message that arrives direct** is acknowledged with `ACK`, direct along the stored path, or by flood if none is
  stored. A request is answered by its `RESP` or `CLI_RE` alone.
- **A message that arrives by flood** is answered with `DATA`/`PATH`, by flood. It carries the route the message came
  by (from the envelope's `path`) and, in the same packet, the message's id as acknowledgement or the whole
  answer (`RESP`, `CLI_RE`, `LOGIN2`) if it fits. One flood, as with MeshCore's path return today, but sealed.
- **The way back.** A node that receives a `PATH` by flood stores the route and returns the route that `PATH` came by
  in a `PATH` of its own, sent direct and with nothing else in it. A `PATH` that arrives direct is stored and never
  answered.
- **A lost acknowledgement.** If a message that was already acknowledged arrives direct again (the same id), the
  direct `ACK` was probably lost, so the first repeat is acknowledged by an `ACK` sent by flood; later repeats
  direct again. On the link of section 2, 9 of the 20 acknowledgements of direct texts arrived this way.
- **Any attempt counts.** An acknowledgement of any attempt acknowledges the message, however late it comes.

## 16. Login

**In short:** logging in to a server proves the password without sending it, inside the pair's authenticated
messages.

The password is proven with CPace, a password-authenticated key exchange (IRTF CFRG draft `draft-irtf-cfrg-cpace`), over
P-384. `C` is the client, `R` the server, `E` the one-time key of the client's `ANON` (17), `pw` a password as UTF-8 without
padding:

```
u     = KDF("cpace.g", pw, id_C, id_R, E; 72) mod p, big-endian        g = map(u)
y     = generate(64) mod (n − 1), plus 1                               Y = x-coordinate of y · g
ISK   = KDF("cpace", x-coordinate of y_C · y_R · g, Y_C, Y_R, id_C, id_R, E, salt16; 32)

LOGIN1 = id4 ‖ [Y_C]                    in the INTRO; no Y_C if the user gave no password
LOGIN2 = Y_R1 ‖ Y_R2 ‖ ...              in the INTRO_RE, after the route (17); empty if there was no Y_C
LOGIN3 = id4 ‖ since4 ‖ t_1 ‖ t_2 ... ‖ [V_C ‖ KDF("login.v1", s, salt16, id_C, id_R, E; 8)]        t_i = KDF("login.c", ISK_i; 8)
RESP   = id4 ‖ status1 ‖ [KDF("login.s", ISK; 8)] ‖ time4 ‖ admin1 ‖ permissions1 ‖ level1        status: 0 in,
                                                                              2 in without a right password (no tag)
```

- `map` is the simplified SWU map of RFC 9380 (6.6.2, with `Z` = −12 from 8.3). The sign of its y-coordinate is left open,
  because only x-coordinates are used after it. It has to run in constant time, as `u` depends on the password.
- **One share for each password.** A server can have one for the admin, one for reading and one for guests, and the client does
  not know which of them its user typed. So the server answers with a share of its own for each one it has set, each with a fresh
  `y`, always in that order; the client calculates an `ISK` with each and sends all tags. At most one matches. Three shares leave no
  room for the route in the `INTRO_RE`: such a first login takes four floods.
- **The client proves first.** A server that sent its own tag with `LOGIN2` would tell anyone who guesses whether the guess was
  right. Now a guess ends in a `LOGIN3` with wrong tags; the server counts it, together with those of version 1, and while there were
  too many it does not answer an `INTRO` that has a `Y_C`.
- The tag in the `RESP` shows that the server knows the password too. A client that does not find it treats the login as refused.
- **The version 1 key.** `V_C` is the client's version 1 public key and `s` the secret it shares with the server's (32 bytes, as version 1
  calculates it). With them the server knows the client under the same key as in version 1: rights, read position and the author of its
  posts are the same in both. A client leaves them out if it has no version 1 key, or if a very long route leaves no room; then its
  key at the server is `id_C`, and no version 1 packet may ever be accepted under that entry. A wrong proof ends the login.
- `since` is the time from which a room server is to send posts; 0 at others.
- **A server that does not let the client in says nothing**, as in version 1: a wrong password costs no answer. The client waits as long
  as for any answer.
- The password never travels, in clear or encrypted, so a login in epoch 0 is as safe as any later one.
- A node that only pretends to be the server (another key, the same name) learns nothing from a login attempt
  but one online guess.
- **Without a password:** no shares and no tags. The server knows the client by its key: it keeps the permissions it has, and
  a stranger becomes a guest where guests need no password.
- **Every login makes a new pair**, through an introduction (17). `LOGIN3` is the first `DATA` of it.
- **Posts.** A room server sends each member the posts since its read position, one at a time, the next when one is acknowledged, as in
  version 1. To a member whose last login was in version 1 it sends them in version 1, and from the first unacknowledged post on to
  any other: the member may have lost its pair, and version 1 needs none.
- **What a server sends long after a login**, alerts and subscriptions of a sensor, stays in version 1 for the same reason.
- A login that gets no answer is over; nothing of it is repeated by itself.

## 17. Anonymous requests and introductions

**In short:** a read-only question to a server without revealing who asks; the same format lets a client
introduce itself to a server that does not know it, or no longer does.

```
e = KDF("e", generate(32); 64) mod (n − 1), plus 1;  E = its public key (48 bytes);  z = ECDH(e, Q_R)

ANON    = hint(R) ‖ E ‖ SIV(KDF("anon", z, E, id_R; 32), H ‖ hint(R) ‖ E, inner)
ANON_RE = rid4 ‖ r4 ‖ SIV(KDF("anon.re", z, E, rid, r4; 32), H ‖ rid ‖ r4, inner)
```

- `rid` is the first 4 bytes of the request's `T8`; `r4` is fresh random from the server. Every attempt is a new `ANON` with a
  new `e`: relays would drop a second identical packet as a duplicate. The asker keeps `z` of its last attempt for `T_ANS` to
  open the answer; for an `INTRO` to a companion it keeps `z` for `T_ASK`, because a user may have to agree first.
- **A question without a login** is a `REQ` (14) in an `ANON`, its answer a `RESP` in the `ANON_RE`. Request types and data are those of
  version 1's anonymous requests: regions, owner, clock. The asker names the way back in it, and the server answers along it; it
  answers only what came direct.
- A server answers only requests that read and change nothing. A replayed request costs one reply that nobody
  else can open.

**Introduction.** A node `I` that needs a new pair with `R` sends an `ANON` with the inner type `INTRO`; the answer
is an `ANON_RE` with `INTRO_RE`:

```
INTRO    = Q_I ‖ data                 data: LOGIN1 to a server; to a companion the value of LINK (section 12)
INTRO_RE = salt16 ‖ data              salt16 = generate(16); data: from a server plen ‖ path ‖ LOGIN2

RK_0 = KDF("boot.intro", z, ECDH(d_I, Q_R), salt16, id_I, id_R; 32)
```

`plen ‖ path` is the route the `INTRO` came by, as in a `PATH` (14), or `plen` = 0xFF alone if it came direct or the route does not
fit. The client stores it, sends `LOGIN3` direct, and if the `INTRO_RE` came by flood puts it into a `PATH` with the route of that
packet. So both know a route after two floods.

1. `R` learns the client's key, applies its policy (blocked keys, limits; a companion takes requests only from a contact whose
   version 1 key signed the `LINK`, and with `enforce` asks its user if it has a pair with it), computes `RK_0` and keeps it
   as a *pending* pair in RAM, for at most `T_ANS` (a companion: `T_ASK`). It holds at most `N_PEND` of them, one per key. An
   existing pair with `I` stays as it is. The same `INTRO` again (the same `E`) gets the same `salt16`, so that a copy does not
   put another pair in place of the one `I` is about to use.
2. `I` starts the pair from `RK_0` as epoch 0 (13.2) and sends its first `DATA`: `LOGIN3`, a guest's first request, or
   between companions a `NEW`. Without the `NEW`, `R` would go on under the old keys until `I`'s user writes something. It is sent once: if it is lost,
   the next text of `I` does the same.
3. When that packet opens, `R` turns the pending pair into the pair, replacing an older one.

**Both at once.** If two companions introduce themselves to each other at the same moment, each would end with the pair the
other one asked for. So a node that waits for an answer and receives an `INTRO` from the same contact compares the ids: the
lower one ignores the other's `INTRO`, the higher one drops its own request and answers. A node that holds a pending pair of a
contact does not introduce itself to it.

`ECDH(d_I, Q_R)` proves both identities, `z` is fresh from the client and `salt16` from `R`: a recorded `INTRO`
yields one answer nobody can use, and recorded messages of the old pair do not open in the new one. An introduction
takes no packet that the login would not take anyway.

- A server may keep its pairs in RAM only; after a reboot its clients log in again. So may a client the pairs with servers. That
  saves the flash writes of the ratchet. A client whose questions stay unanswered several times gives the pair up.
- **Limits.** Reading an `ANON` costs a P-384 operation, and anyone can send one, so a companion reads at most `R_INTRO` per
  minute. Per minute a server answers at most `R_ANON` anonymous requests, `R_INTRO` introductions of keys it does
  not know, and `R_KNOWN` of each key in its client list. The three are counted separately, so neither a stream of
  anonymous requests nor of unknown keys shuts out known clients.

## 18. Channels

**In short:** same channels and keys as today; every post has an 8-byte tag, a timestamp and a nonce, and can
be signed by its sender. Each channel has a mode that says which format to post in.

### 18.1 Posts

A channel is its key, as in version 1: the same `channel_key` serves both formats, and v2 derives its own keys
from it, so no channel is created or shared anew. It goes into the KDF with its own length, 16 or 32 bytes.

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
  of the last `N_GRP` nonces of that channel. When the list is full the entry with the oldest `ts` goes, and from then
  on it also drops posts whose `ts` is not newer than that of the newest entry removed so, so a busy channel does not
  reopen the door to replays. Entries that `T_GRP` keeps out anyway may go without that. One list for all channels is enough.
- As long as its clock is not set, a receiver leaves out the comparison with it and shows what the list lets through. A sender
  whose clock is not set does not post in v2: the others would drop it.
- `inner` starts with its type:

| No. | Inner type | Content |
|---|---|---|
| 1 | `TEXT` | text, at most 165 bytes, the sender's name first as in version 1: `Name: text` |
| 14 | `TEXT_SIGNED` | text, at most 68 bytes, and a signature (18.2) |
| 15 | `BIN` | data type (2 bytes, as in version 1's `GRP_DATA`), then at most 163 bytes for apps |

### 18.2 Signed posts

```
TEXT_SIGNED = text ‖ rb ‖ sign_S(H ‖ KDF("chan.sig", channel_key; 32) ‖ ts4 ‖ r4 ‖ text)
```

`rb` is one byte, the recovery bit (bits 7..1 zero). A receiver recovers the signer's key from the signature under the
rules 1 and 2 of section 12 (with no `id4` to check), and shows the post as from the contact with that key, verified;
if it holds no such contact it shows it as unverified. The recovery costs as much as for an advert. A plain `TEXT` is
unverified: anyone with the channel key can post it under any name. The signature covers the whole channel key, not
only `chan2`: a member could easily make another channel with the same 2 bytes and repeat the post there. Signing
costs 97 bytes and makes the post provable to third parties; the sender chooses it per post.

### 18.3 Channel mode

Channel members are anonymous, so a node cannot learn whether all of them speak v2, and a channel cannot switch
by itself as a contact does (section 24). Each channel a node holds therefore has a mode: v2 if its
name ends in `-v2`, otherwise v1. That fits hashtag channels too: their names have only a-z, 0-9 and hyphens. Their key comes from
the whole name, so `#test-v2` is another
channel than `#test`, and everybody who joins it by its name has the same mode.

| Mode | Posts are sent as | Posts shown |
|---|---|---|
| **v1** (default for every channel) | version 1, so v1 members see them | both formats |
| **v2** | v2 only | v2 only: version 1 posts are ignored |

v2 mode is meant for channels whose members all run v2, such as a private group. Only the user changes the mode.
An app may suggest v2 when it sees v2 posts on a channel in v1 mode; it never switches by itself. The mode
travels with the channel where channels are shared (a share link or QR code carries it), so new members join in
the same mode.

## 19. The post-quantum axis

**In short:** two nodes that both support it run a second ratchet with MIKE keys beside the P-384 one, slowly, in 2
more bytes of some messages. Every message key is made from both ratchets, so a message is safe as long as one of
them is. From the first MIKE ratchet on, everything they send stays safe even against someone who records it today
and owns a quantum computer later.

MIKE is a post-quantum, non-interactive key exchange built on isogenies (ePrint 2026/2377; reference code
`tensor-mike/mike_c`, Apache-2.0). Like Diffie-Hellman on a curve, each side publishes a public key and both compute
the same shared secret from their own private key and the other's public key, so it fits the ratchet of 13.5 without
another message. This draft uses its level I parameters (`p308_633`): public key 80 bytes, private key 29 bytes.
ML-KEM, the post-quantum part of draft 0.2, is dropped: its keys and ciphertexts (about 1,100 bytes each) cost too
much airtime.

**Two ratchets in parallel.** The ratchet of 13.5 turns often, with P-384 keys. The MIKE ratchet has its own
root key `RQ`, its own next keys, turns and flag, and turns once in a while. They meet only in the message key
(13.3). This is nextgens' design. Draft 0.4 mixed the MIKE secret into the X25519 ratchet instead: both sides then
had to agree beforehand which ratchet it goes into, and the two kinds of key competed for the same 2 bytes.

**The MIKE keys.** A pair takes part when both nodes do. Each says so with the flag `PQ` in every `DATA`, and a piece in an
`ACK` says it too; a node sends no pieces before it knows this of its peer. The number of steps a pair
has made is its *generation* `g`, starting with 0. A key belongs to its generation, not to an epoch, and is sent across
as many epochs as it takes:

| Step | Who sends what | `mk` | What it adds |
|---|---|---|---|
| 1st | both sides: the identity key `I` | `mdh(i_X, I_Y)` | proof of who the other side is, and a secret no quantum computer can compute from the traffic |
| 2nd and later | the side whose turn it is: a fresh key `M'` | `KDF("mike.1", d1, d2, d3; 32)` | secrecy that survives a later theft, and the proof again; renewed each time |

with `d1 = mdh(m'_X, K_Y)`, `d2 = mdh(m'_X, I_Y)` and `d3 = mdh(i_X, K_Y)` kept from `Y`'s last step: the step of
13.5, with MIKE. `K_Y` is the fresh key `Y` brought on its last turn, or `I_Y` before its first. Turns run as in 13.5:
the node with `id_lo` brings the key of the 2nd step, then they alternate. At the 2nd step `K_Y` is `I_Y`, so `d1` and
`d2` are the same exchange, and `d3` is the `mk` of the 1st step. Each `I` arrives in
packets that both P-384 identities authenticate; if an advert of its owner with `MIKEH` was heard, it has to match as well. A key is 80 bytes, 40 symbols of the code of 13.4, all of them recovery symbols:
equation `m` has the coefficients `KDF("fec.m", pid, LE16(m); 40)`. `m` and `pid` are those of the `DATA` packet that
carries the piece; in an `ACK`, `m` is `0x8000 + n` and `pid` the id of the acknowledged message. The receiver keeps
the equations it collects, at most `FEC_MAX_M`, across epochs, until the generation ends.

**The step.** It has the shape of 13.5:

```
RQ' = KDF("ratchet.q", RQ, g', mk; 32)        g' = g + 1, 1 byte; the one after 255 is 2
```

1. When a node can compute `mk` (at the 1st step once it holds the peer's `I`; later on its turn at once, otherwise
   once it holds the peer's whole MIKE key), it computes `mk` and `RQ'` in the background, writes `RQ'` to flash, and
   **only then** starts to send `PQH`. The peer may step at any time after that.
2. A node steps before its next message when it has `RQ'` on flash **and** has seen the peer's `PQH` in this
   generation. It also steps when a packet opens with `RQ'` (13.6). If both step first at the same moment, they
   arrive at the same keys.
3. To step, it keeps the current receive chain as `CQr_prev`, sets `RQ = RQ'` and `g = g'`, and moves the keys on as
   in 13.5: after the 1st step the current keys are the identities; after a later one, the side whose turn it was
   keeps its fresh key as its current key, and the other wipes its own current private key and keeps the peer's
   fresh key. Both keep `d2` for the next step; after the 1st step they keep its `mk` in that place. The node then
   wipes `mk`, drops the equations and what it knew about `PQH`, passes the turn (after the 1st step, the node with
   `id_lo` has it), draws its next key if the turn is now its own, and writes the state to flash before it sends,
   acknowledges or acts. The epoch, `n` and the window stay as they are.

Both rules are needed. In the model, pairs got stuck when `PQH` was sent before `RQ'` was on flash, and when a node
stepped without waiting for the peer's `PQH`; with both rules, and one side per step, none did. `mdh` already covers
the identities and all public keys used, so `RQ'` needs no transcript of its own.

**One MIKE exchange.** `mdh` hashes the identities and both public keys together with MIKE's result, as the security
proof of MIKE requires; the reference code's own hash leaves them out:

```
mdh(x, Y) = KDF("mike", id_lo, id_hi, P_lo, P_hi, MIKE.dh(x, Y); 32)
```

`P_lo` is the MIKE public key used in this exchange by the node with `id_lo`, `P_hi` the other's. Before the
computation, a node refuses a key that is not two field elements, that is its own, or that is one of the two values
2 and -2, which are no valid curves. `MIKE.dh` then tests the key itself (it must be a supersingular curve in its
normal form) and reports the result: if it reports an error, its output is never used. A refused key is handled like
a changed identity key (below).

**The MIKE identity.** `i_X = KDF("mike.id", s_X; 29)`, cut to 228 bits and with its lowest three bits set to 011, as
MIKE wants every private key; `I_X` follows from it, and the advert carries `MIKEH = KDF("mike.idh", I_X; 16)` (12).
It comes from the seed `s_X`, like the P-384 key, so it needs no storage or backup of its own and comes back with an
exported identity. It must not come from `d_X`: a quantum computer can compute `d_X` from `Q_X`, but not `s_X`.

A node stores its contact's `I` with the contact at the 1st step, and keeps it when the pair starts again. `I` never
changes for one identity. So if a contact sends an `I` that does not match its `MIKEH` or the stored one, the node
does not use it, stops sending to that contact and tells the user. Nobody but its owner can compute the 1st `mk`, so
an impostor who sends the genuine `I` is stopped by the next message, which cannot be read. A contact counts as
verified when the first packet of generation 1 opens.

**When a piece is sent.** `fem` is there only when it is useful, with `n` the number of the message, or of the
acknowledged one in an `ACK`:

| Situation | `fem` |
|---|---|
| generations 0 and 1, from the first message on | in every `DATA` and `ACK` |
| later generations | in one of four (`n mod 4` is 3) |
| from generation 1 on, the peer's turn; the peer already holds our key (`PQH` seen in this generation), our next key is not ready yet, the packet would become too long, or no MIKE in this pair | absent |

Later generations go slowly because they add the least: secrecy and identity are settled by then, and what is left
is healing after a theft by someone who also has a quantum computer. If only one side sees the other's `PQ` flag, or
pieces are lost, the next step comes later or never, and the P-384 ratchet does not notice.

**What it costs and gives**, from a model that replays the 211 real chat messages of 13.1 with that link's losses:

| | First P-384 or X25519 ratchet, after | Ratchets | MIKE steps 1st / 2nd / 3rd, after | Airtime of all key pieces, over the mesh |
|---|---|---|---|---|
| draft 0.5: X25519 and MIKE, both sides per step | 7 messages | 15 | 19 / 43 / 201 messages | 394 + 181 s |
| this draft: P-384 and MIKE, one side per step | 7 messages | 17 | 19 / 43 / 190 messages | 307 + 126 s |

The texts themselves took about 8,500 s of airtime over that mesh, so the key pieces add about 5 %, the MIKE ones
1.5 %. On a clean link the three MIKE steps come after about 42, 82 and 247 messages, in a one-way conversation on the
bad link after about 41, 82 and 158. The replayed chat took about 5 MIKE exchanges per side.

**What it protects.** `RQ` carries forward and goes into every message key, so one step protects everything after it
against someone who recorded the traffic: they would have to break MIKE as well. From the 2nd step on this holds after
a later theft too, because `m'`, `mk` and the old `RQ` are wiped; the 1st step's secret comes from the two identities
alone, so a later theft of either identity opens what was sent in generation 1. The messages before the first step are
protected by P-384 only. Against someone who stole the state *and* owns a quantum computer, a pair heals only with a
step made from a key the robbed node drew after the theft.

**Who is protected against an active attacker with a quantum computer.** Every message key comes from `RQ` too, so
from the 1st step on, a broken P-384 key alone is not enough to forge messages in that pair: both sides have proven
their MIKE identity, and every later step proves it again. A thief who copied a node's flash can pose as that node,
but not as its contacts towards it, so they cannot sit unnoticed between the two. What is left:

- *First contact.* `I` is protected by P-384 alone, through the packets that carry it or the signature over its `MIKEH`.
  Someone who can break P-384 with a quantum computer before the first MIKE step can put in an `I` of their own and
  stays between the two nodes. A code shown in person can carry `KDF("mike.fp", I; 16)`, which closes this.
- *A restarted pair* (13.7) starts again with generation 0, and its 1st step uses the stored `I`, so it is verified
  as soon as that step is made. Until then, a node shows a contact whose `I` it had stored as not verified, and it
  ignores a missing `PQ` flag for such a contact.

Logins, introductions, adverts and channels stay classical.

**Why never alone, and why P-384.** MIKE is young; P-384 is in every message key, so a break of MIKE costs only the
post-quantum property, never the classical one. nextgens holds that 128-bit curves are no longer enough, so v2 uses
P-384 for the identities and the frequent ratchet, with fresh keys. A P-384 key is 48 bytes, 16 pieces of 3 bytes; with
pieces only from the side whose turn it is, the ratchet turns slightly more often than X25519 did in draft
0.5 (13.5).

**Cost, measured** (one level I shared secret; MIKE's field arithmetic in 32-bit words, written in assembly for
each chip; key pairs and shared secrets bit-identical to the reference code from a fixed seed):

| Chip | Key pair | Shared secret | Stack |
|---|---|---|---|
| nRF52840, 64 MHz | 0.30 s | 2.3 s | 27 KB |
| ESP32-S3, 240 MHz | 0.20 s | 1.55 s | 27 KB |

The stack can be halved: with 5 stored pairs of points in the 2-isogeny chain instead of 9, and the setup in the places
the chain does not use yet, the same result takes 13 KB and about 10 % more time (measured in ZephCore).

MIKE's code is at most about 56 KB on the nRF52840 and 76 KB on the ESP32-S3, plus 12 KB for SHAKE (sizes before
unused functions are removed).

**What is stored.** Per pair, `RQ`, `CQr_prev`, `RQ'` and the kept `d2` (32 bytes each), the current and the next key
(80 bytes each; an own private key takes 29 of them), the contact's `I` (80) and `g` (1): 369 bytes. Own public keys
are not stored: they are computed again (0.3 s on the nRF52840) when needed after a reboot. The equations collected for
the peer's key, up to 288 bytes (`m`, `pid` and the piece, 2 bytes each), go into a pool that all pairs share, with
`N_POOL` places. When the pool is full, the pair that has been idle longest loses its equations and collects again
later: its peer keeps sending pieces until it sees `PQH`. It must not be a random pair: in the model, dropping
equations at random at one piece in a hundred cost half of the second MIKE steps, and at one in twenty all of them,
although no pair got stuck.

**Where it runs.** Key pairs and `mk` are computed in the background; no packet ever waits for them. From the 3rd
step on, `mk` takes two new shared secrets (one at the 2nd), about 4.6 s on the nRF52840 and 3.1 s on the ESP32-S3,
one after the other on the same stack (the third is kept from the step before). Two rules follow:

- a computation interrupted by a reboot starts again from what is on flash. A node that was about to step calculates the
  public half of its own fresh key again as well: it is not stored, and the peer may still need pieces of it;
- a node computes for one pair at a time, and other pairs wait, because each computation needs the whole stack below.

In the model, an `mk` that took as long as 20 messages only made its step come later.

MeshCore's firmware runs in one main loop, which must not stop for seconds: a build sets `PQ` only if it can run
MIKE in a task of its own, below the main loop's priority, with 13 KB of stack or more. Boards without an operating system
or without that memory do not set `PQ` and lose nothing else.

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
| `DATA` | one key per epoch and `n`, window of `N_WIN` per epoch, keys of older epochs deleted | nothing that changes something runs twice; a `TEXT` may open once more, with the same id (13.7) |
| `ACK` | keyed on the message | nothing pending: ignored |
| `ANON` | none needed: read-only; an `INTRO` creates only a pending pair | as before |
| `ANON_RE` | bound to the request by `rid`, `z` kept `T_ANS` or `T_ASK` | dropped |
| `GROUP` | clock window and nonce list (`ts4 ‖ r4`) | a replay within `T_GRP` is shown once more |
| `TRACE` | duplicate table per leg | a replayed trace runs once more, at most two sends per relay |
| `CONTROL` | duplicate table; at most `N_DISC` answers in `T_DISC` | answered once more |

## 21. Parameters

Starting values, to be tuned with the reference model.

| Name | Meaning | Value |
|---|---|---|
| flood RTT | wait for the answer to a flood | 500 ms + 48 × the airtime of the packet sent |
| `N_WIN` | receive window per epoch, in message numbers | 16 |
| `N_SAVE` | send counter reserved per flash write | 16 |
| `N_ID` | message ids remembered per active pair | 8 |
| `N_PAIR` | pairs a node has flash for, set per build | about 35 on an nRF52 companion with 100 KB extra flash, 9 with only 28 KB, otherwise the number of contacts; servers: their client limit |
| `N_POOL` | pairs that collect a MIKE key at the same time | 16 (8 with 28 KB) |
| `FEC_HEAD`, `FEC_MID` | source symbols sent first, recovery symbols after them | 10, 4 |
| `FEC_MAX`, `FEC_MAX_M` | equations kept for a candidate (5 bytes each), for a MIKE key (6 bytes each) | 24, 48 |
| `R_ANON`, `R_INTRO`, `R_KNOWN` | anonymous answers; introductions of unknown keys; introductions per known key; each per minute | 6, 6, 3 |
| `N_PEND` | pending introductions | 4 |
| `T_ANS` | how long an asker keeps `z`, after its last attempt, and a server a pending pair | flood RTT |
| `T_ASK` | the same between two companions, where a user has to agree (17) | 24 h |
| `T_TRY` | how long logins and questions to a server go out in version 1 after one got no answer in v2 | 24 h |
| `T_LINK` | how long a node sends `LINK` adverts after making its v2 identity (12) | 30 days |
| `T_GRP` | channel clock window | ±10 min |
| `N_GRP` | channel nonces remembered | 64 |
| `N_DISC`, `T_DISC`, `T_DISC_J` | discovery answers, in this time; random delay | 4, 120 s, 10 airtimes of the answer |

**Flood RTT.** MeshCore waits 500 ms + 16 airtimes today. On the link of section 2 that is about 5 seconds, while
answers to floods took 8 to 15, so an asker would have given up, and deleted the key to the answer, before most of
them arrived. 48 airtimes give about 15 seconds there.

## 22. Sizes compared with version 1

Overhead is every byte except the text itself and the parts both versions share (header, path length, path); the
checksum has its own row. Version 1 pads its encryption to 16-byte blocks, so its overhead varies with the text
length; v2 does not pad.

| | Version 1 | v2 | Difference |
|---|---|---|---|
| Channel post | 8 + padding (0 to 15) | 19 | −4 to +11 |
| Direct message | 9 + padding (0 to 15) | 19; 22 from the side whose turn it is; 2 more with a MIKE piece | −5 to +15 |
| ACK | 4 to 6 | 8 to 13 | +2 to +9 |
| Advert with name and position | 100 + data | 104 + data + 4 (field labels) | +8; 18 more with `MIKEH` |
| Path, per hop | 1 (default) | 2 | +1 |
| Scope, one region | 4 | 2 | −2 |
| Checksum, every packet | none | 2 | +2 |
| Key exchange | none | none: 3 bytes of every message and `ACK` of the side whose turn it is, and 2 more in some with MIKE | |
| First login to a server | anonymous login request | `INTRO` 158 bytes of body, `INTRO_RE` 34 + route + 48 for each password, `LOGIN3` 22 + route + 8 for each password, `RESP` 34 | |
| Longest text: message, channel post | 160, 160 | 162, 165 | +2, +5 |

Channel texts include the sender's name, as today ("Name: text").

**Storage.** 220 bytes of flash per pair, 589 with the MIKE ratchet, plus 4.5 KB for the pool of section 19;
nothing for contacts without a pair. A contact's key is 48 bytes instead of 32. Version 1 leaves about 28 KB free on an
nRF52 companion with 100 KB of extra flash and full lists (350 contacts, 100 adverts, 40 channels), which is room for
about 35 pairs. An epoch costs two to three flash writes: the ratchet, one per 16 messages sent, and the decoded
candidate on the side whose turn it was not. Each command, post or login received adds one, each MIKE step two.

A message text is limited to 162 bytes so that it fits with a piece; on the sender's turn a `fec` cannot be left out,
because the receiver expects it.

## 23. Security notes

- **Path.** Relays write it and share no key with the endpoints, so nobody can authenticate it: a relay can
  claim a route it is not on. 2-byte path hashes make that harder to aim; route choice is the defence.
- **Relay amplification.** A relay cannot check end-to-end tags, so it forwards a forged or modified packet
  once, like any other new packet. That costs the attacker what sending its own packets costs. A trace is
  bounded to two sends per relay (section 9), discovery to `N_DISC` answers in `T_DISC` (section 10).
- **Hints and pair ids.** `hint(R)` in `ANON` points to about one node in 256, and never to the caller.
  `pid2` links the packets of one sender in one epoch; it changes at every ratchet and is derived from keys an
  onlooker does not hold.
- **Epoch 0.** Its keys come from the two identity keys alone: someone who later steals either identity key can open
  the messages sent before the first ratchet, and someone who holds one already can read and forge them. For a pair
  that started with an introduction this takes the key of the node that was asked. Later epochs are protected as
  13.1 says.
- **The next key in clear.** The pieces of a candidate are not encrypted: it is a public key, and the tag protects it
  against changes.
- **Tag length.** 8 bytes, as nextgens proposed: a forgery succeeds with probability 2^-64 per try, and every epoch
  re-authenticates both identities (13.5).
- **Recovered keys.** Every advert and signed post yields some key; `id4` and the stored contact keys are what reject
  changed ones (12). Making an advert whose recovered key matches a given `id4` takes about 2^32 recoveries, and yields
  a new identity, not anyone else's.
- **Links.** A `LINK` is only as strong as the version 1 key that signed it (12).
- **Clock.** Channel posts need a clock within `T_GRP`. Adverts need one that does not go back: a node that once
  advertised with a clock in the future is ignored until its real clock passes that time, as today. Conversations do
  not depend on it.
- **Post-quantum.** Covered by section 19 for pairs that both support it: secrecy and proof of identity from the 1st
  MIKE step on, secrecy that survives a later theft from the 2nd. Channels, adverts, logins, introductions and the
  messages before the 1st step are classical.

## 24. Coexistence with version 1

**In short:** the user chooses `off`, `on` or `enforce`. With `on`, v2 is used with contacts that speak it, and version 1
after a message that v2 did not deliver, until v2 is answered again. With `enforce`, a contact known to speak v2 gets nothing else.

A node that speaks v2 keeps its version 1 stack and its version 1 key as they are. A v2 identity has its own key, so a
v2 advert belongs to a version 1 contact only through a `LINK` that the contact's version 1 key signed (12). The contact
stays what it was, with its version 1 key and its stored version 1 advert; the v2 key is kept beside it, and the app may
mark it, for example with "(v2)" after the name.

| | `off` | `on` | `enforce` |
|---|---|---|---|
| Adverts | version 1 | both kinds | v2 only |
| Contacts whose v2 key we have | version 1 | v2, or version 1 after a message that v2 did not deliver | v2 only; their version 1 packets are dropped |
| Other contacts | version 1 | version 1 | version 1 |
| v2 packets received | dropped, not relayed | read and relayed | read and relayed |

**Which version a text goes out in, with `on`.** Each contact with a v2 key is in one of three states:

| State | Entered when | A new text goes out as |
|---|---|---|
| **trial** | an accepted `LINK` | v2 |
| **v2** | proof that the contact received a v2 packet of ours | v2 |
| **v2 only** | its last `DATA` or v2 advert had `V2O` set | v2, always: it would drop version 1. Without `V2O` in a later one, back to **v2** |

**A message keeps its version.** All tries of a message, direct and flooded, go out in the version of the first one. That a direct
try is lost says something about the route, not about v2; the flooded tries that follow have to be v2 as well, or v2 never gets
the way that works. The number of tries is up to the app, as in version 1. And the receiver sees one message in one version,
not two that it has to recognise as the same.

**Fall back.** When a new text is due and an earlier one was not delivered (no try acknowledged, and the time to wait after the last
one is over), the new one and those after it go out in version 1. Each of them that is acknowledged shows that the contact
is there and the route works; the node then sends one **handshake** in v2, and nothing else by itself. The first answer
to a v2 packet of ours ends this: the next new text is v2 again. Handshakes take turns:

- a `NEW` in the pair the node has (at most 23 bytes): enough if packets were only lost;
- an `INTRO` (section 17): needed if the contact does not have the pair. It comes first in **trial**, where the contact may never have heard
  our advert.

A text also goes out in version 1, without being a failure of v2, when the stored route has 1-byte hashes and v2 packets do not
travel inside version 1, or when the contact has no free place for its pair (`N_PAIR`, 13.2).

A command is never repeated in the other version, because it would run twice.

**Proof** is any packet that authenticates and that the contact could only send after it had received one of ours:
an `ACK`, an answer (`RESP`, `INTRO_RE`, `LOGIN2`), a `PATH` that acknowledges or that came direct in return for
ours (section 15), or a packet of epoch 1 or later. So the side that answered a trial gets its proof as well.
A v2 advert is no proof: anyone can record it and send it again somewhere no relay speaks v2.

**What `on` does not protect against.** Someone who can block v2 packets keeps the pair on version 1, whose check is only
2 bytes long, and can forge version 1 messages as today. That is the price of never losing a contact, and why `enforce`
exists.

**`enforce`.** A node sets `V2O` in its adverts and in every `DATA`, so the other side stops trying version 1:

- Version 1 messages, requests, logins and commands under the key of a contact with a v2 key are dropped. The node may
  tell its user that this happened, at most once a day per contact. The notice proves nothing, since anyone can cause it.
- A version 1 advert of such a contact may update its name and position, because it is signed with the linked
  version 1 key. It never changes the state or the route.
- There is no fall back: a message that v2 does not deliver fails, and the app must not suggest leaving `enforce` because
  of it: whoever blocks v2 packets would only have to wait for a tap.
- Contacts without a v2 key are reached in version 1 as before. A node that shall not speak version 1 at all needs
  contacts that all have one.
- It asks for v2 from the first `LINK` on, without proof. Where relays do not pass v2, such a contact cannot be reached.

**Adverts.** With `on` a node sends a version 1 advert and, 15 seconds later, a v2 advert in the same mode (flood or
zero hop): servers automatically as often as today, companions when their user asks. With `enforce` it sends the v2 one
alone, and a version 1 advert only by hand, one at a time: on the CLI with `advert.v1`, in an app with a command of its own
(section 26).

Version 1 relays drop every v2 packet, so v2 reaches only as far as relays that speak v2 (section 25). They also check the
signature of adverts.

Channels follow their mode instead (18.3).

## 25. Rollout

1. **Relays first.** MeshCore relays learn to forward v2 packets (Part B: envelope checks, route, hop limit,
   scope, duplicate table, advert signature, trace and discovery rules) without reading the rest. A relay that only
   forwards v2 and has no v2 identity keeps sending version 1 adverts. Version 1 stays as it is. This is a small change
   and harmless to everything else. Relays that do not have it drop v2 packets, so v2 reaches as far as updated relays
   do.
2. **Endpoints next.** Nodes speak v2 to each other; contacts switch as section 24 says, as routes that carry v2
   appear. Because nodes advertise in v2 only, one that is updated before the relays around it can be discovered only
   by v2 nodes in direct range, until its user sends a version 1 advert.

Improvements to version 1 itself, such as a limit on traces that visit the same relay again and again, are separate
proposals and not part of v2.

## 26. Companion protocol

**In short:** phone apps keep working unchanged; the firmware does the v2 work.

The firmware maps v2 onto today's frames:

- a contact record gets its state (section 24), and a channel record its mode (18.3);
- where a frame carries a contact's 32-byte public key, a v2 contact is named by its id (section 11), and a linked
  contact keeps its version 1 key there; a v2 contact shared or exported is its last stored advert without
  `LINK`;
- the expected-ACK code shown to the app is `KDF("ack.app", k_n; 4)`, one per attempt; when an acknowledgement
  arrives, the firmware reports the code of the last attempt of that message;
- the timestamp the app gives a message is its id (section 14); the app already keeps it the same in its retries;
- the timeouts reported to the app follow the flood RTT of section 21;
- login, CLI, requests, channel posts and channel data use the existing commands; the firmware runs the ratchet, the
  login exchange, the introductions and the post-quantum exchange itself.

The existing advert command sends a v2 advert. New optional frames expose what is new: setting a channel's mode first,
sending a version 1 advert, the setting of section 24, "start again" for a
contact and the question on the other side (13.7), later the pair's epoch, its post-quantum status, a contact that is
not verified or sent another MIKE identity (section 19), and verified channel senders. An app that does not know them
ignores them.

Version 1's raw packets (`RAW_CUSTOM`) have no v2 form; apps that use them keep using version 1.

## 27. Open points

- **Epoch 0.** Messages before the first ratchet (13.1) rely on the identity keys only. Accepted in this draft,
  because every faster start costs flooded bytes.
- **Share of MIKE pieces.** One of four from generation 2 on (section 19). Measured for draft 0.5: one of eight saved
  little more airtime, and all of them cost twice as much; not measured again with one side per step.
- **P-384.** The hash inside ECDSA: SHA-384 and the nonce of RFC 6979, as standardised (FIPS 186-5), or Ascon for
  both, which keeps one primitive but is not standard ECDSA. Every relay pays a key recovery per advert, 153 ms on an
  nRF52840 against 18 ms for Ed25519 with its CryptoCell. Not measured yet: signing, recovery on the CryptoCell, and
  other chips (ESP32-C3 and C6, STM32WL, RP2040). Signed posts lose 32 bytes of text.
- **Links.** Whether 30 days of `LINK` adverts are enough, and whether a contact should be able to ask for one.
- **Turns.** The first turn goes by id order. Letting the first sender take it brings the first MIKE step a few
  messages sooner on a slow link (14 instead of 19 in the replayed chat), but needs a tie rule; kept simple.
- **Flash wear**, and the file layout of the pair states.
- **Trials and adverts.** In a replay of the 211 chat messages with every relay on v2, both sides had switched after
  8 messages, as fast as with extra floods for the test. A mesh where only some relays speak v2 will be slower and
  was not modelled, nor was how long a node stays unseen by version 1 nodes when its user sends no version 1 advert.
- **Version 1 advert tails.** A version 1 receiver checks the signature over the first 32 bytes of an advert's app
  data and forwards the rest untouched (MeshCore `src/Mesh.cpp`), so a version 1 advert padded to 32 bytes can carry
  52 more bytes through old relays, unsigned. The MIKE identity (80 bytes, over two adverts) would fit and checks
  itself against `MIKEH`. Both long-term keys would then be known before the first message, and MIKE would protect a
  pair from its first message, for about 47 % more airtime per version 1 advert that carries a part (SF7, 62.5 kHz,
  a 113-byte advert). Not in this draft, and of little use while version 1 adverts are sent only by hand.
- **Signalling v2 to version 1 contacts.** This draft uses the v2 advert. nextgens' earlier proposal signals inside
  version 1 messages instead; current receivers accept only one non-zero byte after a text's terminator (the
  extended attempt byte, values 4 to 254), so such a signal would have to use that byte.
- **Pair ids.** Whether relays or receivers need a packet identifier as well (nextgens suggested one),
  given that the duplicate hash already covers the whole body.
- **Counter limit.** A sender whose `n` reaches `0x8000` in one epoch must stop and start the pair again. This takes
  32,768 messages without a single completed round, so it should not happen while anything comes back.
- **Fountain code.** GF(2^8) or GF(2), and the order of source and recovery symbols.
- **MIKE for authentication** (section 19) follows the shape of the P-384 one. The authors prove MIKE secure for
  long-term keys used with many partners, some of them hostile (their theorem 5.1), under a new assumption. To be
  reviewed: the identity step first, then fresh keys one side per step; deriving `i` from the seed; and the step
  built from three exchanges, which the paper does not cover.
- **MIKE parameters.** This draft uses the authors' fast set for level I. Its margin rests on the best attacks
  known, one of them from 2026, and on attackers with limited memory; the authors' link to the underlying hard
  problem needs a further assumption for it. Their rigorous set (`p374_117`) avoids both: 96-byte keys, 48 pieces
  instead of 40, and 1.3 to 2.2 times the computing time in their tables. Level III (`p474_593`) has 122-byte keys
  and about three times the time. Also open: a dedicated squaring routine (about 0.1 s less on the nRF52840), and
  review of the assembly by someone other than its author.
- **Channel posts without a clock.** A receiver whose clock is not set yet shows a replay once more after each restart. Is that better
  than showing nothing?
- **CPace** (section 16): the encoding is a proposal and needs review: `E` as the session id, which only the client chooses; one share
  for each password; x-coordinates only.
- Advert field types beyond those of section 12, and how today's advert extras map to them.
- The parameter values, from the reference model and a bench run.
- The exact frames of section 26.
