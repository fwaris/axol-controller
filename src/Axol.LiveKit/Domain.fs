namespace Axol.LiveKit

open System

type EncodedVideoTransport =
    | EncodedDataChannel
    | EncodedRtp

module EncodedVideoTransport =
    let wire (transport: EncodedVideoTransport) : string =
        match transport with
        | EncodedDataChannel -> "data_v1"
        | EncodedRtp -> "rtp_v1"

/// Independent participant connections keep bulk away from movement authority.
type LinkPurpose =
    | Control
    | Media
    | Bulk

type SessionBinding =
    { Session: Guid
      RobotIdentity: string
      DesktopIdentity: string
      Server: Uri
      RoomPrefix: string }

type LinkState =
    | Opening
    | Connected
    | Interrupted of string
    | Closed

module RoomNames =
    let suffix =
        function
        | Control -> "control"
        | Media -> "media"
        | Bulk -> "bulk"

    let topology = "single_room_separate_links_v1"

    /// All lanes and the native video subscriber join one session-scoped room.
    /// Purpose remains in participant identities and targeted data delivery.
    let name (binding: SessionBinding) (_purpose: LinkPurpose) : string = binding.RoomPrefix
