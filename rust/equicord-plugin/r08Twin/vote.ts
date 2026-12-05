/*
 * `/vote target:@you` in the text chat of the stream's voice channel, sent the way Discord sends a command you type.
 * Only when the app asks, and the app asks only after you confirmed it with a second Go.
 */

/** Discord's option types. */
const USER = 6;
const STRING = 3;
/** Votes come at most this often. */
export const VOTE_COOLDOWN_MS = 10_000;

export interface Command {
    id: string;
    application_id: string;
    version: string;
    name: string;
    type?: number;
    options?: { type: number; name: string; }[];
}

/** The voice channel of a stream key such as `guild:1:2:3`, if it is on `guild`. */
export function streamChannel(key: string, guild: string): string | undefined {
    const [kind, g, channel] = key.split(":");
    return kind === "guild" && g === guild && channel ? channel : undefined;
}

/** The `/vote` command among a server's commands, and its option for whom to vote for. */
export function findVote(commands: Command[] | undefined): { command: Command; option: { type: number; name: string; }; } | string {
    const command = commands?.find(c => c.name === "vote" && (c.type ?? 1) === 1);
    if (!command) return "the server has no /vote command";
    const option = command.options?.find(o => o.type === USER)
        ?? command.options?.find(o => o.name === "target" && o.type === STRING);
    return option ? { command, option } : "/vote has no option for whom to vote for";
}

/** The body of the request Discord makes for `/vote target:@me`. */
export function voteRequest(cmd: Command, option: { type: number; name: string; }, me: { id: string; username: string; },
    where: { guild: string; channel: string; session: string; nonce: string; }) {
    return {
        type: 2,
        application_id: cmd.application_id,
        guild_id: where.guild,
        channel_id: where.channel,
        session_id: where.session,
        nonce: where.nonce,
        data: {
            version: cmd.version,
            id: cmd.id,
            name: cmd.name,
            type: 1,
            options: [{ type: option.type, name: option.name, value: option.type === USER ? me.id : me.username }],
            application_command: cmd,
            attachments: [],
        },
    };
}
