// SPDX-License-Identifier: Apache-2.0
//! The reference's sort, where its order of equal elements is a value.
//!
//! `std::sort` / `std::ranges::sort` are not stable. The reference links libc++ (22.1.8): its sort
//! leaves a range below 24 elements to sorting networks and insertion sort, which keep equal
//! elements in input order; above that the partitioning reorders them in a way that depends on the
//! whole input.

/// libc++'s `std::sort` / `std::ranges::sort` with a comparator (`__sort_dispatch` →
/// `__introsort`, the non-branchless path a non-arithmetic element takes), element for element:
/// the same permutation of equal elements as the reference. `less` is the strict weak order.
pub fn libcxx_sort_by<T: Clone>(v: &mut [T], mut less: impl FnMut(&T, &T) -> bool) {
    if v.is_empty() {
        return;
    }
    // `2 * __bit_log2(len)`.
    let depth = 2 * (usize::BITS - 1 - v.len().leading_zeros()) as usize;
    let mut s = Sorter { v, less: &mut less };
    s.introsort(0, s.v.len(), depth, true);
}

struct Sorter<'a, T, F> {
    v: &'a mut [T],
    less: &'a mut F,
}

impl<T: Clone, F: FnMut(&T, &T) -> bool> Sorter<'_, T, F> {
    fn lt(&mut self, a: usize, b: usize) -> bool {
        (self.less)(&self.v[a], &self.v[b])
    }

    /// `__sort3`: the branching network.
    fn sort3(&mut self, x: usize, y: usize, z: usize) -> bool {
        if !self.lt(y, x) {
            if !self.lt(z, y) {
                return false;
            }
            self.v.swap(y, z);
            if self.lt(y, x) {
                self.v.swap(x, y);
            }
            return true;
        }
        if self.lt(z, y) {
            self.v.swap(x, z);
            return true;
        }
        self.v.swap(x, y);
        if self.lt(z, y) {
            self.v.swap(y, z);
        }
        true
    }

    fn sort4(&mut self, x1: usize, x2: usize, x3: usize, x4: usize) {
        self.sort3(x1, x2, x3);
        if self.lt(x4, x3) {
            self.v.swap(x3, x4);
            if self.lt(x3, x2) {
                self.v.swap(x2, x3);
                if self.lt(x2, x1) {
                    self.v.swap(x1, x2);
                }
            }
        }
    }

    fn sort5(&mut self, x1: usize, x2: usize, x3: usize, x4: usize, x5: usize) {
        self.sort4(x1, x2, x3, x4);
        if self.lt(x5, x4) {
            self.v.swap(x4, x5);
            if self.lt(x4, x3) {
                self.v.swap(x3, x4);
                if self.lt(x3, x2) {
                    self.v.swap(x2, x3);
                    if self.lt(x2, x1) {
                        self.v.swap(x1, x2);
                    }
                }
            }
        }
    }

    /// `__insertion_sort` (guarded) and `__insertion_sort_unguarded` (the element before
    /// `first` bounds the scan).
    fn insertion_sort(&mut self, first: usize, last: usize, guarded: bool) {
        if first == last {
            return;
        }
        for i in first + 1..last {
            if self.lt(i, i - 1) {
                let t = self.v[i].clone();
                let (mut j, mut k) = (i, i - 1);
                loop {
                    self.v[j] = self.v[k].clone();
                    j = k;
                    if guarded && j == first {
                        break;
                    }
                    k -= 1;
                    if !(self.less)(&t, &self.v[k]) {
                        break;
                    }
                }
                self.v[j] = t;
            }
        }
    }

    /// `__insertion_sort_incomplete`: sorts small ranges outright; else insertion-sorts until
    /// the eighth move, and says whether it finished.
    fn insertion_sort_incomplete(&mut self, first: usize, last: usize) -> bool {
        match last - first {
            0 | 1 => return true,
            2 => {
                if self.lt(last - 1, first) {
                    self.v.swap(first, last - 1);
                }
                return true;
            }
            3 => {
                self.sort3(first, first + 1, last - 1);
                return true;
            }
            4 => {
                self.sort4(first, first + 1, first + 2, last - 1);
                return true;
            }
            5 => {
                self.sort5(first, first + 1, first + 2, first + 3, last - 1);
                return true;
            }
            _ => {}
        }
        let mut j = first + 2;
        self.sort3(first, first + 1, j);
        let mut count = 0;
        for i in j + 1..last {
            if self.lt(i, j) {
                let t = self.v[i].clone();
                let mut k = j;
                j = i;
                loop {
                    self.v[j] = self.v[k].clone();
                    j = k;
                    if j == first {
                        break;
                    }
                    k -= 1;
                    if !(self.less)(&t, &self.v[k]) {
                        break;
                    }
                }
                self.v[j] = t;
                count += 1;
                if count == 8 {
                    return i + 1 == last;
                }
            }
            j = i;
        }
        true
    }

    /// `__partition_with_equals_on_right`: the pivot at `first`; returns its place and whether
    /// the range was already partitioned.
    fn partition_right(&mut self, mut first: usize, mut last: usize) -> (usize, bool) {
        let begin = first;
        let pivot = self.v[first].clone();
        loop {
            first += 1;
            if !(self.less)(&self.v[first], &pivot) {
                break;
            }
        }
        if begin == first - 1 {
            while first < last {
                last -= 1;
                if (self.less)(&self.v[last], &pivot) {
                    break;
                }
            }
        } else {
            loop {
                last -= 1;
                if (self.less)(&self.v[last], &pivot) {
                    break;
                }
            }
        }
        let already = first >= last;
        while first < last {
            self.v.swap(first, last);
            loop {
                first += 1;
                if !(self.less)(&self.v[first], &pivot) {
                    break;
                }
            }
            loop {
                last -= 1;
                if (self.less)(&self.v[last], &pivot) {
                    break;
                }
            }
        }
        let pivot_pos = first - 1;
        if begin != pivot_pos {
            self.v[begin] = self.v[pivot_pos].clone();
        }
        self.v[pivot_pos] = pivot;
        (pivot_pos, already)
    }

    /// `__partition_with_equals_on_left`: elements equal to the pivot go left of it; returns the
    /// start of what remains to sort.
    fn partition_left(&mut self, mut first: usize, mut last: usize) -> usize {
        let begin = first;
        let pivot = self.v[first].clone();
        if (self.less)(&pivot, &self.v[last - 1]) {
            loop {
                first += 1;
                if (self.less)(&pivot, &self.v[first]) {
                    break;
                }
            }
        } else {
            loop {
                first += 1;
                if !(first < last && !(self.less)(&pivot, &self.v[first])) {
                    break;
                }
            }
        }
        if first < last {
            loop {
                last -= 1;
                if !(self.less)(&pivot, &self.v[last]) {
                    break;
                }
            }
        }
        while first < last {
            self.v.swap(first, last);
            loop {
                first += 1;
                if (self.less)(&pivot, &self.v[first]) {
                    break;
                }
            }
            loop {
                last -= 1;
                if !(self.less)(&pivot, &self.v[last]) {
                    break;
                }
            }
        }
        let pivot_pos = first - 1;
        if begin != pivot_pos {
            self.v[begin] = self.v[pivot_pos].clone();
        }
        self.v[pivot_pos] = pivot;
        first
    }

    /// Past the depth limit `__introsort` sorts what is left as a heap: `__partial_sort` of the
    /// whole range, which is `__make_heap` then `__sort_heap`.
    fn heap_sort(&mut self, first: usize, last: usize) {
        let len = last - first;
        for start in (0..len / 2).rev() {
            self.sift_down(first, len, start);
        }
        for n in (2..=len).rev() {
            self.pop_heap(first, n);
        }
    }

    /// `__sift_down`: the element at `start` sinks below its greater child (the right one only when
    /// strictly greater) until no child ranks above it; a child it ties with still passes it.
    fn sift_down(&mut self, first: usize, len: usize, mut start: usize) {
        let greater_child = |s: &mut Self, at: usize| {
            let c = 2 * at + 1;
            if c + 1 < len && s.lt(first + c, first + c + 1) { c + 1 } else { c }
        };
        let mut child = greater_child(self, start);
        if self.lt(first + child, first + start) {
            return;
        }
        let top = self.v[first + start].clone();
        loop {
            self.v[first + start] = self.v[first + child].clone();
            start = child;
            if (len - 2) / 2 < child {
                break;
            }
            child = greater_child(self, start);
            if (self.less)(&self.v[first + child], &top) {
                break;
            }
        }
        self.v[first + start] = top;
    }

    /// `__pop_heap` over the first `len` elements: the greatest to the end, the hole taken to a leaf
    /// (`__floyd_sift_down`), the last element dropped in it and sifted up (`__sift_up`).
    fn pop_heap(&mut self, first: usize, len: usize) {
        let top = self.v[first].clone();
        let mut hole = 0;
        loop {
            let mut child = 2 * hole + 1;
            if child + 1 < len && self.lt(first + child, first + child + 1) {
                child += 1;
            }
            self.v[first + hole] = self.v[first + child].clone();
            hole = child;
            if child > (len - 2) / 2 {
                break;
            }
        }
        if hole == len - 1 {
            self.v[first + hole] = top;
            return;
        }
        let t = std::mem::replace(&mut self.v[first + len - 1], top);
        while hole > 0 {
            let parent = (hole - 1) / 2;
            if !(self.less)(&self.v[first + parent], &t) {
                break;
            }
            self.v[first + hole] = self.v[first + parent].clone();
            hole = parent;
        }
        self.v[first + hole] = t;
    }

    /// `__introsort`.
    fn introsort(&mut self, mut first: usize, mut last: usize, mut depth: usize, mut leftmost: bool) {
        const LIMIT: usize = 24;
        const NINTHER_THRESHOLD: usize = 128;
        loop {
            let len = last - first;
            match len {
                0 | 1 => return,
                2 => {
                    if self.lt(last - 1, first) {
                        self.v.swap(first, last - 1);
                    }
                    return;
                }
                3 => {
                    self.sort3(first, first + 1, last - 1);
                    return;
                }
                4 => {
                    self.sort4(first, first + 1, first + 2, last - 1);
                    return;
                }
                5 => {
                    self.sort5(first, first + 1, first + 2, first + 3, last - 1);
                    return;
                }
                _ => {}
            }
            if len < LIMIT {
                self.insertion_sort(first, last, leftmost);
                return;
            }
            if depth == 0 {
                self.heap_sort(first, last);
                return;
            }
            depth -= 1;
            let half = len / 2;
            if len > NINTHER_THRESHOLD {
                self.sort3(first, first + half, last - 1);
                self.sort3(first + 1, first + (half - 1), last - 2);
                self.sort3(first + 2, first + (half + 1), last - 3);
                self.sort3(first + (half - 1), first + half, first + (half + 1));
                self.v.swap(first, first + half);
            } else {
                self.sort3(first + half, first, last - 1);
            }
            if !leftmost && !self.lt(first - 1, first) {
                first = self.partition_left(first, last);
                continue;
            }
            let (i, already) = self.partition_right(first, last);
            if already {
                let fs = self.insertion_sort_incomplete(first, i);
                if self.insertion_sort_incomplete(i + 1, last) {
                    if fs {
                        return;
                    }
                    last = i;
                    continue;
                } else if fs {
                    first = i + 1;
                    continue;
                }
            }
            self.introsort(first, i, depth, leftmost);
            leftmost = false;
            first = i + 1;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // 30 elements of keys 0..3 (`i * 7 % 4`), the ids as libc++ leaves them.
    const LIBCXX_30: [u32; 30] = [8, 28, 24, 20, 4, 16, 0, 12, 15, 11, 7, 19, 3, 23, 27, 10, 14, 6, 18, 22, 2, 26, 9, 13, 5, 17, 21, 25, 1, 29];

    #[test]
    fn libcxx_sort_reorders_ties_as_the_reference_does() {
        // 30 elements, keys 0..3 by `i * 7 % 4`, ids in input order.
        let mut v: Vec<(u32, u32)> = (0..30).map(|i| (i * 7 % 4, i)).collect();
        libcxx_sort_by(&mut v, |a, b| a.0 < b.0);
        let ids: Vec<u32> = v.iter().map(|x| x.1).collect();
        assert!(v.windows(2).all(|w| w[0].0 <= w[1].0));
        assert_eq!(ids, LIBCXX_30);
        // Below the insertion limit ties stay in input order.
        let mut w: Vec<(u32, u32)> = (0..23).map(|i| (i * 7 % 4, i)).collect();
        libcxx_sort_by(&mut w, |a, b| a.0 < b.0);
        assert!(w.windows(2).all(|p| p[0].0 < p[1].0 || (p[0].0 == p[1].0 && p[0].1 < p[1].1)));
    }

    // 100 keys an adversary chose so that each partition is as uneven as it can be (pairs of them
    // equal), and the ids in the order libc++'s own `std::sort` left them.
    const ADVERSE: [u32; 100] = [0, 36, 1, 36, 2, 35, 3, 35, 4, 34, 5, 34, 6, 33, 7, 33, 8, 32, 9, 32, 10, 31, 11, 12, 50, 48, 49, 48, 47, 47, 46, 46, 45, 45, 44, 44, 43, 43, 42, 42, 41, 41, 40, 40, 39, 39, 38, 38, 37, 37, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 31, 30, 30, 29, 29, 28, 28, 27, 27, 26, 26, 25, 25, 24, 24, 23, 23, 22, 22, 21, 21, 20, 20, 19, 19, 18, 18, 17, 17, 16, 16, 15, 15, 14, 14, 13, 13, 12, 0];
    const LIBCXX_ADVERSE: [u32; 100] = [99, 0, 2, 50, 51, 4, 6, 52, 8, 53, 10, 54, 55, 12, 14, 56, 16, 57, 58, 18, 59, 20, 22, 60, 23, 98, 97, 96, 95, 94, 93, 92, 90, 91, 88, 89, 87, 86, 85, 84, 83, 82, 81, 80, 79, 78, 77, 76, 75, 74, 73, 72, 71, 70, 68, 69, 66, 67, 64, 65, 62, 63, 21, 61, 19, 17, 15, 13, 11, 9, 7, 5, 3, 1, 48, 49, 47, 46, 45, 44, 43, 42, 41, 40, 38, 39, 37, 36, 35, 34, 33, 32, 31, 30, 29, 28, 27, 25, 26, 24];

    const HEAP_KEYS: [u32; 48] = [1, 3, 1, 1, 0, 1, 0, 1, 2, 0, 3, 1, 1, 3, 0, 2, 0, 2, 2, 1, 2, 2, 0, 1, 2, 2, 2, 2, 0, 1, 1, 0, 0, 2, 2, 3, 3, 3, 2, 1, 3, 1, 3, 1, 2, 3, 0, 0];
    const LIBCXX_HEAP: [u32; 48] = [4, 46, 47, 6, 14, 32, 22, 16, 28, 9, 31, 29, 2, 12, 11, 5, 23, 43, 41, 19, 39, 30, 0, 3, 7, 27, 26, 25, 24, 21, 44, 20, 18, 38, 8, 17, 34, 33, 15, 13, 10, 45, 42, 40, 1, 37, 36, 35];

    // Rule (libc++ `__introsort`): past the depth limit the range left is sorted as a heap, and equal
    // elements are left where the heap's moves put them. A buffering option list of a large net gets
    // there; it was refused, at the end of an hour's run.
    #[test]
    fn a_range_past_the_depth_limit_is_sorted_as_a_heap() {
        let mut v: Vec<(u32, u32)> = ADVERSE.into_iter().zip(0..).collect();
        libcxx_sort_by(&mut v, |a, b| a.0 < b.0);
        assert_eq!(v.iter().map(|x| x.1).collect::<Vec<_>>(), LIBCXX_ADVERSE);
        // `__introsort` at depth 0: the heap alone, four keys, every sift meets a tie
        let mut h: Vec<(u32, u32)> = HEAP_KEYS.into_iter().zip(0..).collect();
        Sorter { v: &mut h, less: &mut |a: &(u32, u32), b: &(u32, u32)| a.0 < b.0 }.introsort(0, HEAP_KEYS.len(), 0, true);
        assert_eq!(h.iter().map(|x| x.1).collect::<Vec<_>>(), LIBCXX_HEAP);
    }

    // Every case of a file libc++ wrote (instruments/rsz/sort-order/introsort-cases.cc): `I depth
    // keys.. | ids..` is `__introsort` at that depth limit, `S -1 ..` is `std::sort`.
    #[test]
    #[ignore = "needs VYGES_LIBCXX_SORT_CASES"]
    fn every_case_libcxx_wrote() {
        let text = std::fs::read_to_string(std::env::var("VYGES_LIBCXX_SORT_CASES").unwrap()).unwrap();
        for (k, line) in text.lines().enumerate() {
            let (head, ids) = line.split_once('|').unwrap();
            let mut w = head.split_whitespace();
            let (tag, depth) = (w.next().unwrap(), w.next().unwrap().parse::<i64>().unwrap());
            let mut v: Vec<(i64, usize)> = w.map(|x| x.parse().unwrap()).zip(0..).collect();
            let mut less = |a: &(i64, usize), b: &(i64, usize)| a.0 < b.0;
            let n = v.len();
            if tag == "I" { Sorter { v: &mut v, less: &mut less }.introsort(0, n, depth as usize, true) } else { libcxx_sort_by(&mut v, less) }
            let want: Vec<usize> = ids.split_whitespace().map(|x| x.parse().unwrap()).collect();
            assert_eq!(v.iter().map(|x| x.1).collect::<Vec<_>>(), want, "case {k}: {tag} {depth}, {n} elements");
        }
    }

    // Rule: above 16 a tie's order depends on introsort's partitioning — refused, not guessed.
}
