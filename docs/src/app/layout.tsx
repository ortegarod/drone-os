import type { Metadata } from "next";
import { Geist, JetBrains_Mono, Space_Grotesk } from "next/font/google";
import { RootProvider } from "fumadocs-ui/provider/next";
import "./globals.css";

const geistSans = Geist({
  variable: "--font-geist-sans",
  subsets: ["latin"],
});

const spaceGrotesk = Space_Grotesk({
  variable: "--font-display",
  subsets: ["latin"],
  weight: ["500", "600", "700"],
});

const jetbrainsMono = JetBrains_Mono({
  variable: "--font-jetbrains-mono",
  subsets: ["latin"],
});

export const metadata: Metadata = {
  title: {
    default: "DroneOS | Open-Source Software for Autonomous Drone Missions",
    template: "%s | DroneOS",
  },
  description:
    "Run autonomous drone missions without starting from scratch. Open-source Command Center, onboard safety, Python SDK, and simulation for PX4 drones.",
  metadataBase: new URL("https://droneos.dev"),
  alternates: {
    canonical: "https://droneos.dev",
  },
  icons: {
    icon: [
      { url: "/favicon.ico", sizes: "48x48" },
      { url: "/brand/droneos-mark.svg", type: "image/svg+xml" },
    ],
    apple: [{ url: "/apple-touch-icon.png", sizes: "180x180", type: "image/png" }],
  },
  openGraph: {
    title: "DroneOS | Open-Source Software for Autonomous Drone Missions",
    description:
      "Run autonomous drone missions without starting from scratch. Open-source Command Center, onboard safety, Python SDK, and simulation for PX4 drones.",
    url: "https://droneos.dev",
    siteName: "DroneOS",
    type: "website",
    images: [
      {
        url: "/og-image.png",
        width: 1200,
        height: 630,
        alt: "DroneOS Command Center live simulated flight",
      },
    ],
  },
  twitter: {
    card: "summary_large_image",
    title: "DroneOS | Open-Source Software for Autonomous Drone Missions",
    description:
      "Run autonomous drone missions without starting from scratch. Open-source Command Center, onboard safety, Python SDK, and simulation for PX4 drones.",
    images: ["/og-image.png"],
  },
  keywords: [
    "drone",
    "autonomous",
    "PX4",
    "ROS 2",
    "BVLOS",
    "SDK",
    "command center",
    "open source",
    "DroneOS",
    "robotics",
  ],
};

export default function RootLayout({
  children,
}: Readonly<{
  children: React.ReactNode;
}>) {
  return (
    <html
      lang="en"
      suppressHydrationWarning
      className={`${geistSans.variable} ${spaceGrotesk.variable} ${jetbrainsMono.variable}`}
    >
      <body className="flex min-h-screen flex-col">
        <RootProvider theme={{ defaultTheme: "dark", enableSystem: true }}>
          {children}
        </RootProvider>
      </body>
    </html>
  );
}
