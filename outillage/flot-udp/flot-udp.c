// SPDX-License-Identifier: ISC
/*
 * flot-udp : flot UDP descendant pour l'essai W10 (désauthentification sous
 * trafic), à lancer sur la borne. Envoie des datagrammes aussi vite que la
 * pile les prend, pendant une durée donnée, sans rien attendre du pair.
 *
 *   flot-udp <adresse IPv4> <secondes> [octets=1400] [port=9]
 *
 * Construction : outillage/flot-udp/construit.sh (chaîne croisée d'OpenWrt).
 */
#include <arpa/inet.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

int main(int argc, char **argv)
{
	struct sockaddr_in a = { .sin_family = AF_INET };
	static char buf[1472];
	unsigned long n = 0, err = 0;
	struct timespec t0, t;
	int s, len, secs;

	if (argc < 3 || inet_pton(AF_INET, argv[1], &a.sin_addr) != 1) {
		fprintf(stderr, "usage : %s <adresse IPv4> <secondes> [octets] [port]\n", argv[0]);
		return 2;
	}
	secs = atoi(argv[2]);
	len = argc > 3 ? atoi(argv[3]) : 1400;
	a.sin_port = htons(argc > 4 ? atoi(argv[4]) : 9);
	if (secs < 1 || secs > 120 || len < 1 || len > (int)sizeof(buf)) {
		fprintf(stderr, "durée de 1 à 120 s, taille de 1 à %zu octets\n", sizeof(buf));
		return 2;
	}
	s = socket(AF_INET, SOCK_DGRAM, 0);
	if (s < 0) {
		perror("socket");
		return 1;
	}
	clock_gettime(CLOCK_MONOTONIC, &t0);
	t = t0;
	do {
		if (sendto(s, buf, len, 0, (struct sockaddr *)&a, sizeof(a)) < 0)
			err++;
		else
			n++;
		if (!(n & 63))
			clock_gettime(CLOCK_MONOTONIC, &t);
	} while (t.tv_sec - t0.tv_sec < secs);
	printf("%lu datagrammes de %d octets en %d s (%lu refus)\n", n, len, secs, err);
	close(s);
	return 0;
}
