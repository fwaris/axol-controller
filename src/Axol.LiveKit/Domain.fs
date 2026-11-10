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

/// Separate room connections keep bulk transfers away from movement authority.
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

    let name (binding: SessionBinding) purpose =
        binding.RoomPrefix + "-" + suffix purpose
