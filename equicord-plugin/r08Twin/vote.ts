/*
 * `/vote target:@you` in the text chat of the stream's voice channel, sent the way Discord sends a command you type.
 * Only when the app asks, and the app asks only after you confirmed it with a second Go.
 */

/** Discord's option types. */
const USER = 6;
const STRING = 3;
const MENTIONABLE = 9;
const WHO = [USER, MENTIONABLE, STRING];
type Option = { type: number; name: string; };
/** Votes come at most this often. */
export const VOTE_COOLDOWN_MS = 10_000;

export interface Command {
    id: string;
    application_id: string;
    version: string;
    name: string;
    type?: number;
    options?: Option[];
}

/** The voice channel of a stream key such as `guild:1:2:3`, if it is on `guild`. */
export function streamChannel(key: string, guild: string): string | undefined {
    const [kind, g, channel] = key.split(":");
    return kind === "guild" && g === guild && channel ? channel : undefined;
}

/** The option of one `/vote` command that takes whom to vote for: `target`, or else one that takes a person. */
function whoOption(c: Command): Option | undefined {
    const usable = (c.options ?? []).filter(o => WHO.includes(o.type));
    return usable.find(o => o.name === "target") ?? usable.find(o => o.type !== STRING);
}

/**
 * The `/vote` command among a server's commands, and its option for whom to vote for. Other bots have a /vote too
 * (InviteLogger does), so the robot's bot, whose name has "R08" in it, comes first.
 */
export function findVote(commands: Command[] | undefined, apps: { id: string; name: string; }[] = []):
    { command: Command; option: Option; } | string {
    const robots = apps.filter(a => /r08/i.test(a.name)).map(a => a.id);
    const votes = (commands?.filter(c => c.name === "vote" && (c.type ?? 1) === 1) ?? [])
        .sort((a, b) => Number(robots.includes(b.application_id)) - Number(robots.includes(a.application_id)));
    if (!votes.length) return "the server has no /vote command";
    for (const command of votes) {
        const option = whoOption(command);
        if (option) return { command, option };
    }
    // Discord left the options out: `/vote target:@you`, as it is typed.
    const bare = votes.find(c => !c.options);
    if (bare) return { command: bare, option: { type: USER, name: "target" } };
    const found = votes.map(c => (c.options ?? []).map(o => `${o.name} (type ${o.type})`).join(", ") || "no options");
    return `/vote has no option for whom to vote for; it has ${found.join("; and another /vote has ")}`;
}

/** The body of the request Discord makes for `/vote target:@me`. */
export function voteRequest(cmd: Command, option: Option, me: { id: string; username: string; },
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
            options: [{ type: option.type, name: option.name, value: option.type === STRING ? `<@${me.id}>` : me.id }],
            application_command: cmd,
            attachments: [],
        },
    };
}
